"""CAN integration: OBD decoding, the simulated bus, capture/diff, DBC, the ESP32 client,
and the AI tools built on top."""

import asyncio
import copy

import pytest

from aac import config
from aac.can import BoxCan, CanError, NoCan, open_can
from aac.can import obd
from aac.can.analysis import Dbc, diff, record, summarize
from aac.can.simbus import VIN, SimCarBus
from aac.car import Car
from aac.engine import CanObdEngine
from aac.server import build_server
from aac.sim import SimBox


# ---- OBD decoding ---------------------------------------------------------------------

def test_obd_decoders():
    assert obd.decode_pid(0x0C, bytes([0x1A, 0xF8])) == {"name": "rpm", "value": 1726, "unit": "rpm"}
    assert obd.decode_pid(0x05, bytes([90]))["value"] == 122
    assert obd.decode_pid(0x42, bytes([0x37, 0x14]))["value"] == 14.1
    assert obd.decode_pid(0x99, b"\x00") is None
    assert obd.dtc_text(0x03, 0x01) == "P0301"
    assert obd.dtc_text(0xC1, 0x23) == "U0123"
    assert obd.decode_dtcs(3, bytes([0x43, 2, 0x03, 0x01, 0x04, 0x20])) == ["P0301", "P0420"]
    assert obd.decode_dtcs(3, bytes([0x43, 0])) == []
    assert obd.decode_vin(bytes([0x49, 0x02, 0x01]) + VIN.encode()) == VIN
    assert obd.decode_supported(0, bytes([0x80, 0, 0, 1])) == [0x01, 0x20]
    with pytest.raises(obd.ObdError):
        obd.check_answer(1, bytes([0x7F, 0x01, 0x12]))
    with pytest.raises(obd.ObdError):
        obd.check_answer(1, bytes([0x41, 0x0D, 0]), 0x0C)


# ---- the simulated bus ---------------------------------------------------------------------

@pytest.fixture
def bus():
    b = SimCarBus(fake_clock=True)
    b.advance(200)
    return b


def test_sim_traffic_and_ids(bus):
    ids = {row["id"] for row in bus.ids()}
    assert ids == {"0C9", "1F5", "2A5", "3E9"}
    r = bus.frames(0, 5)
    assert len(r["frames"]) == 5 and r["next"] == 5


def test_sim_obd(bus):
    ecu, data = bus.obd(bytes([1, 0x0C]))
    assert ecu == 0x7E8 and data[:2] == bytes([0x41, 0x0C])
    _, data = bus.obd(bytes([9, 2]))
    assert obd.decode_vin(data) == VIN
    _, data = bus.obd(bytes([3]))
    assert obd.decode_dtcs(3, data) == ["P0301", "P0420"]
    _, data = bus.obd(bytes([4]))
    _, data = bus.obd(bytes([3]))
    assert obd.decode_dtcs(3, data) == []
    with pytest.raises(CanError):
        bus.obd(bytes([1, 0x99]))  # unsupported PID: the ECU stays silent


def test_sim_actions_and_raw(bus):
    assert bus.action("can_lock")["ok"]
    bus.advance(100)
    assert bus.locked
    assert bus.send(0x2A0, bytes([2]))["ok"]
    assert not bus.locked
    assert not bus.send(0x123, bytes([1]))["ok"]  # not allow-listed


def test_sim_speed_feeds_box_guard():
    box = SimBox(clock=lambda: 0)
    bus = SimCarBus(box=box, fake_clock=True)
    bus.speed_kph = 60
    bus.advance(100)
    box.advance(20)
    assert bus.speed_mph() == pytest.approx(37.3, abs=0.1)
    assert not box.start()["ok"]
    assert "moving" in box.set("ignition", True)["error"]


def test_capture_diff_finds_lock_byte(bus):
    sleep = lambda s: bus.advance(int(s * 1000))  # noqa: E731
    base = record(bus, 2, sleep=sleep)
    bus.action("can_lock")
    change = record(bus, 1, sleep=sleep)
    found = diff(base, change)
    assert found == [{"id": "2A5", "new_id": False, "bytes": {"0": ["01"]}, "baseline_values": {"0": ["00"]}}]
    rows = {r["id"]: r for r in summarize(base)}
    assert rows["1F5"]["changing_bytes"] == [0] and rows["0C9"]["hz"] == pytest.approx(100, abs=2)


def test_dbc_decode_and_encode(tmp_path, bus):
    dbc = tmp_path / "car.dbc"
    dbc.write_text('''VERSION ""
NS_ :
BS_:
BU_: BODY
BO_ 1001 SPEED: 8 BODY
 SG_ VehicleSpeed : 23|16@0+ (0.01,0) [0|655.35] "km/h" BODY
BO_ 677 BODY_STATUS: 4 BODY
 SG_ DoorsLocked : 0|1@1+ (1,0) [0|1] "" BODY
 SG_ Lights : 8|1@1+ (1,0) [0|1] "" BODY
BO_ 678 LIGHTS_CMD: 1 BODY
 SG_ LightsOn : 0|1@1+ (1,0) [0|1] "" BODY
''')
    d = Dbc(str(dbc))
    bus.speed_kph = 42.5
    bus.advance(50)
    frames = record(bus, 0.3, sleep=lambda s: bus.advance(int(s * 1000)))
    latest = d.latest(frames)
    assert latest["SPEED"]["VehicleSpeed"] == pytest.approx(42.5)
    assert latest["BODY_STATUS"]["DoorsLocked"] == 0
    assert d.encode("LIGHTS_CMD", {"LightsOn": 1}) == (0x2A6, b"\x01", False)


# ---- the ESP32 client --------------------------------------------------------------------

class FakeEsp:
    def __init__(self):
        self.calls = []

    def _call(self, method, path, **params):
        self.calls.append((method, path, params))
        if path == "can/frames":
            return {"ok": True, "last_seq": 2, "next": 2, "dropped": 0,
                    "frames": [[1, 10, "7E8", 0, "04410C1AF8000000"], [2, 12, "18DAF110", 1, "01"]]}
        if path == "can/obd":
            return {"ok": True, "ecu": "7E8", "data": "410C1AF8"}
        return {"ok": True}

    def status(self):
        return {"speed_mph": 12.5, "can_actions": [{"name": "lock_cmd", "role": 4}]}


def test_box_can_client():
    esp = FakeEsp()
    b = BoxCan(esp)
    fr = b.frames(0)["frames"]
    assert fr[0].id == 0x7E8 and fr[0].data[1] == 0x41 and fr[1].ext and fr[1].id == 0x18DAF110
    assert b.obd(bytes([1, 0x0C])) == (0x7E8, bytes.fromhex("410C1AF8"))
    assert esp.calls[-1][2] == {"tx": "7DF", "req": "010c", "ext": 0}
    b.send(0x2A0, b"\x01")
    assert esp.calls[-1][2] == {"id": "2A0", "data": "01", "ext": 0}
    assert b.actions() == [{"name": "lock_cmd", "role": "lock"}]
    assert b.speed_mph() == 12.5


def test_open_can():
    assert isinstance(open_can({"backend": "none"}), NoCan)
    with pytest.raises(CanError):
        NoCan().status()
    with pytest.raises(CanError):
        open_can({"backend": "box"}, box=SimBox(clock=lambda: 0))
    with pytest.raises(ValueError):
        open_can({"backend": "bogus"})


# ---- the AI tools ----------------------------------------------------------------------------

@pytest.fixture
def car(tmp_path):
    cfg = copy.deepcopy(config.DEFAULTS)
    cfg["audit_log"] = str(tmp_path / "audit.jsonl")
    box = SimBox(clock=lambda: 0)
    bus = SimCarBus(box=box, fake_clock=True)
    bus.advance(100)

    def sleep(s):
        box.advance(int(s * 1000))
        bus.advance(int(s * 1000))

    c = Car(cfg, box=box, can=bus, engine=CanObdEngine(bus), sleep=sleep)
    return c, box, bus


def test_engine_over_can(car):
    c, _, _ = car
    data = {r["name"]: r["value"] for r in c.read_engine_data()["data"]}
    assert data["rpm"] == 0 and data["coolant_f"] == 72
    assert {x["code"] for x in c.read_fault_codes()["codes"]} == {"P0301", "P0420"}
    assert c.read_vin() == {"ok": True, "vin": VIN}
    assert c.clear_fault_codes()["needs_confirmation"]
    assert c.clear_fault_codes(confirm=True)["ok"]
    assert c.read_fault_codes()["codes"] == []


def test_start_shows_up_on_can(car):
    c, _, _ = car
    assert c.start_engine(confirm=True)["ok"]
    assert c.obd_query("010C")["decoded"]["value"] == 720


def test_obd_query_refuses_clear(car):
    c, _, _ = car
    assert "clear_fault_codes" in c.obd_query("04")["error"]


def test_can_speed_blocks_ignition_tools(car):
    c, _, bus = car
    bus.speed_kph = 80
    bus.advance(50)
    assert "moving" in c.start_engine(confirm=True)["error"]
    assert "moving" in c.set_control("ignition", True)["error"]


def test_role_fallback_to_can_actions(car):
    c, box, bus = car
    for ch in box.logic.channels:  # pretend this car has no lock/lights relays
        if ch.role in ("lock", "lights"):
            ch.role = "other"
    r = c.lock_doors()
    assert r["ok"] and r["via"] == "CAN action can_lock"
    bus.advance(100)
    assert bus.locked
    assert c.headlights(True)["via"] == "CAN action can_lights_on"
    assert bus.lights
    c.headlights(False)
    assert not bus.lights


def test_can_tools(car):
    c, _, bus = car
    st = c.can_status()
    assert st["mode"] == "normal" and len(st["actions"]) == 4
    assert c.can_list_ids()["count"] == 4
    cap = c.can_capture(0.5)
    assert cap["frames"] > 50 and {r["id"] for r in cap["by_id"]} == {"0C9", "1F5", "2A5", "3E9"}
    assert c.can_capture(0.05, ids=["2A5"])["frames"] <= 2
    assert not c.can_find_changes()["ok"]
    c.can_record_baseline(2)
    bus.action("can_lock")
    found = c.can_find_changes(1)["changes"]
    assert found[0]["id"] == "2A5"
    assert c.can_send_frame("2A6", "01")["needs_confirmation"]
    assert c.can_send_frame("2A6", "01", confirm=True)["ok"] and bus.lights
    assert not c.can_send_frame("123", "01", confirm=True)["ok"]
    assert not c.can_send_frame("2A6", "zz", confirm=True)["ok"]
    assert c.can_action("can_unlock")["ok"]
    assert "no DBC" in c.can_decode()["error"]


def test_mcp_lists_can_tools(car):
    c, _, _ = car
    names = {t.name for t in asyncio.run(build_server(c).list_tools())}
    assert {"can_status", "can_capture", "can_find_changes", "obd_query", "read_vin", "can_send_frame"} <= names
