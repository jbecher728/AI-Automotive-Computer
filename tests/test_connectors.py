"""Connectors and the builder."""

import copy
import json
import re

import pytest
import yaml

from aac import build, config
from aac.can.core import CanCore, CanFrame, CanPolicy, SpeedSignal
from aac.can.simbus import SimCarBus
from aac.car import Car
from aac.connectors import (CONNECTORS_DIR, ConnectorError, MultiEngine, load_catalog, open_sources,
                            parse_choice)
from aac.sim import SimBox

CAT = load_catalog()
ECUS = ["megasquirt", "haltech", "speeduino", "rusefi", "holley"]


def test_catalog_and_self_tests():
    assert set(CAT) == {"megasquirt", "haltech", "speeduino", "rusefi", "holley", "obd2-can", "obd2-elm327",
                        "chrysler-sbec"}
    for cid, c in CAT.items():
        assert build.self_test(c) == [], cid
        assert (c.path / "SETUP.md").exists(), cid


# ---- decoding known bytes, straight from each protocol's definition --------------------------

def dec(cid, **params):
    return CAT[cid].decoder(params)


def test_megasquirt_known_frame():
    d = dec("megasquirt")
    # map 35.0 kPa, 800 rpm, clt 190.0 F, tps 5.0 %  (big-endian, base 1512)
    got = d.decode(CanFrame(1512, bytes([0x01, 0x5E, 0x03, 0x20, 0x07, 0x6C, 0x00, 0x32])))
    assert got == {"map_kpa": 35.0, "rpm": 800, "coolant_f": 190.0, "throttle_pct": 5.0}
    got = d.decode(CanFrame(1514, bytes([147, 146, 0xFF, 0xEC, 0, 0, 0, 0])))  # afr tgt 14.7, afr 14.6, ego -2.0
    assert got["afr_target"] == 14.7 and got["afr"] == 14.6 and got["ego_correction_pct"] == -2.0
    got = d.decode(CanFrame(1516, bytes([0x00, 0x86, 0, 0, 0, 0, 0, 0])))  # 13.4 m/s
    assert got["speed_mph"] == pytest.approx(29.98, abs=0.01)


def test_megasquirt_custom_base_id():
    d = dec("megasquirt", base_id="0x600")
    assert d.decode(CanFrame(0x600, bytes([0, 0, 0x03, 0x20, 0, 0, 0, 0])))["rpm"] == 800
    assert d.decode(CanFrame(1512, bytes(8))) is None


def test_haltech_and_speeduino_known_frames():
    for cid in ("haltech", "speeduino"):
        d = dec(cid)
        assert d.decode(CanFrame(0x360, bytes([0x03, 0x84, 0x01, 0x90, 0x00, 0x14, 0, 0])))["rpm"] == 900
        t = d.decode(CanFrame(0x3E0, bytes([0x0E, 0x10, 0x0B, 0xB8, 0, 0, 0, 0])))  # 360.0 K, 300.0 K
        assert t["coolant_f"] == pytest.approx(188.33, abs=0.01) and t["intake_air_f"] == pytest.approx(80.33, abs=0.01)
        p = d.decode(CanFrame(0x361, bytes([0x0C, 0x6A, 0x0A, 0xC6, 0, 0, 0, 0])))  # 317.8-101.3 kPa = 216.5 kPa gauge
        assert p["fuel_pressure_psi"] == pytest.approx(31.40, abs=0.01)
        assert dec(cid).decode(CanFrame(0x370, bytes([0x03, 0xE8, 0, 3, 0, 0, 0, 0])))["speed_mph"] == pytest.approx(62.14, abs=0.01)


def test_rusefi_known_frame():
    d = dec("rusefi")
    got = d.decode(CanFrame(0x201, bytes([0x84, 0x03, 0x58, 0x02, 10, 0, 100, 0])))  # little-endian
    assert got["rpm"] == 900 and got["timing_deg"] == 12.0 and got["speed_mph"] == pytest.approx(62.14, abs=0.01)
    got = d.decode(CanFrame(0x203, bytes([0x2C, 0x04, 130, 70, 0, 0, 0, 100])))
    assert got["coolant_f"] == 194.0 and got["intake_air_f"] == 86.0 and got["map_kpa"] == pytest.approx(35.6, abs=0.05)


def test_holley_against_real_capture():
    d = dec("holley")
    latest = {}
    for line in (CONNECTORS_DIR / "holley" / "samples" / "holley_racepak_idle.log").read_text().splitlines():
        m = re.search(r"\s([0-9A-Fa-f]{8})#([0-9A-Fa-f]*)", line)
        if m:
            got = d.decode(CanFrame(int(m.group(1), 16), bytes.fromhex(m.group(2)), True))
            latest.update(got or {})
    assert 900 < latest["rpm"] < 2000            # fast idle
    assert 13.0 < latest["battery_v"] < 14.6     # charging
    assert 38 < latest["fuel_pressure_psi"] < 46  # typical EFI regulator
    assert 20 < latest["map_kpa"] < 60            # idle vacuum
    assert 13.5 < latest["afr_target"] < 14.8
    assert latest["speed_mph"] == 0


def test_holley_serial_filter():
    f = CanFrame(0x1E0012D0, bytes.fromhex("3D750CD300052C34"), True)
    assert dec("holley", serial="720").decode(f)["rpm"] == pytest.approx(1324.2, abs=0.1)
    assert dec("holley", serial="999").decode(f) is None
    assert dec("holley").decode(CanFrame(0x1E0012D0, bytes(8), False)) is None  # must be 29-bit


@pytest.mark.parametrize("cid", ECUS)
def test_generated_firmware_speed_signal_decodes_the_ecu(cid):
    """The builder's speed signal, fed to the port of the firmware's CAN logic, must read the speed
    that the connector itself encodes. This is what makes the box's own moving guard work."""
    d = dec(cid)
    sp = d.speed_signal()
    core = CanCore([], SpeedSignal(sp["id"], sp["ext"], sp["start_byte"], sp["n_bytes"], sp["big_endian"],
                                   sp["scale"], sp["offset"], sp["kph"], sp["id_mask"], sp["signed"]),
                   CanPolicy(), lambda f: True)
    values = dict(CAT[cid].sim_values(), speed_mph=37.0)
    for f in d.encode(values):
        core.on_frame(f, 100)
    assert core.speed_known(100)
    assert core.speed_mph == pytest.approx(37.0, abs=0.7)  # rusEFI sends whole km/h


# ---- running on the simulator ---------------------------------------------------------------

def make_car(tmp_path, sources):
    cfg = copy.deepcopy(config.DEFAULTS)
    cfg["audit_log"] = str(tmp_path / "audit.jsonl")
    box = SimBox(clock=lambda: 0)
    bus = SimCarBus(box=box, fake_clock=True)
    bus.advance(50)
    engine = open_sources(sources, box, bus)

    def sleep(s):
        box.advance(int(s * 1000))
        bus.advance(int(s * 1000))

    return Car(cfg, box=box, can=bus, engine=engine, sleep=sleep), bus


@pytest.mark.parametrize("cid", ECUS)
def test_each_ecu_end_to_end(tmp_path, cid):
    car, _ = make_car(tmp_path, [{"connector": cid}])
    off = {r["name"]: r["value"] for r in car.read_engine_data()["data"]}
    assert off["rpm"] == 0
    assert car.start_engine(confirm=True)["ok"]
    on = {r["name"]: r["value"] for r in car.read_engine_data()["data"]}
    assert on["rpm"] == pytest.approx(CAT[cid].sim_values()["rpm"], abs=1)
    assert "coolant_f" in on and "battery_v" in on
    assert "trouble codes" in car.read_fault_codes()["error"]


def test_multi_source_merge(tmp_path):
    car, _ = make_car(tmp_path, [{"connector": "megasquirt"}, {"connector": "obd2-can"}])
    rows = car.read_engine_data()["data"]
    src = {r["name"]: r["source"] for r in rows}
    assert src["rpm"] == "connector:megasquirt"      # first source wins
    assert src["run_time_s"] == "can_obd2"           # only OBD-II has it
    codes = car.read_fault_codes()["codes"]
    assert {c["code"] for c in codes} == {"P0301", "P0420"}   # from OBD-II; MegaSquirt has none


def test_open_sources_errors():
    with pytest.raises(ConnectorError):
        open_sources([{"connector": "nope"}])
    with pytest.raises(ConnectorError):
        open_sources([{"connector": "megasquirt"}], can=None)
    with pytest.raises(ConnectorError):
        open_sources([])
    assert isinstance(open_sources([{"connector": "megasquirt"}], can=SimCarBus(fake_clock=True)), MultiEngine)


# ---- the builder -----------------------------------------------------------------------------

def test_parse_choice():
    assert parse_choice("holley:serial=123456") == ("holley", {"serial": "123456"})
    assert parse_choice("megasquirt") == ("megasquirt", {})
    with pytest.raises(ConnectorError):
        parse_choice("holley:serial")


def test_plan_rules():
    with pytest.raises(build.BuildError, match="can't share one CAN bus"):
        build.plan([("holley", {}), ("megasquirt", {})], "box", CAT)
    with pytest.raises(build.BuildError, match="did you mean holley"):
        build.plan([("holly", {})], "box", CAT)
    with pytest.raises(build.BuildError, match="has no setting"):
        build.plan([("megasquirt", {"serial": "1"})], "box", CAT)
    with pytest.raises(build.BuildError, match="need"):
        build.plan([("rusefi", {})], None, CAT)
    with pytest.raises(build.BuildError, match="twice"):
        build.plan([("rusefi", {}), ("rusefi", {})], "box", CAT)
    p = build.plan([("megasquirt", {}), ("obd2-can", {}), ("obd2-elm327", {})], "box", CAT)
    assert p["bitrate"] == 500000 and p["needs_tx"]
    assert build.plan([("obd2-elm327", {})], None, CAT)["can_backend"] is None


def test_firmware_header():
    h = build.firmware_header(build.plan([("megasquirt", {})], "box", CAT))
    assert "#define CAN_BITRATE 500000" in h and "#define CAN_TX_ENABLED false" in h
    assert "{0x5EC, false, 0, 2, true, 0.36f, 0.0f, true, 0xFFFFFFFFUL, false}" in h
    h = build.firmware_header(build.plan([("holley", {"serial": "720"})], "box", CAT))
    assert "#define CAN_BITRATE 1000000" in h and "0x1E0492D0" in h and "0xFFFFFFFFUL, true}" in h
    h = build.firmware_header(build.plan([("obd2-can", {})], "box", CAT))
    assert "#define CAN_TX_ENABLED true" in h and "AAC_BUILD_SPEED" not in h
    h = build.firmware_header(build.plan([("holley", {})], "python-can", CAT))
    assert "#define CAN_ENABLED false" in h


def test_write_keeps_the_rest_of_aac_yaml(tmp_path):
    cfgp = tmp_path / "aac.yaml"
    cfgp.write_text(yaml.safe_dump({"box": {"url": "http://aac.local", "token": "secret"},
                                    "policy": {"moving_mph": 3}}))
    p = build.plan([("haltech", {})], "python-can", CAT, "slcan", "/dev/ttyACM0")
    build.write(p, cfgp, tmp_path / "out", tmp_path / "fw")
    cfg = yaml.safe_load(cfgp.read_text())
    assert cfg["box"]["token"] == "secret" and cfg["policy"]["moving_mph"] == 3
    assert cfg["engine"] == {"adapter": "connectors", "sources": [{"connector": "haltech", "params": {}}]}
    assert cfg["can"]["backend"] == "python-can" and cfg["can"]["bitrate"] == 1000000
    assert cfg["can"]["interface"] == "slcan" and cfg["can"]["channel"] == "/dev/ttyACM0"
    assert cfg["can"]["dbc"] == "connectors/haltech/haltech_broadcast.dbc"
    assert cfg["can"]["speed"]["id"] == 0x370 and cfg["can"]["tx_enabled"] is False
    assert (tmp_path / "aac.yaml.bak").exists()
    guide = (tmp_path / "out" / "SETUP.md").read_text()
    assert "## Haltech" in guide and "sudo ip link set /dev/ttyACM0" in guide
    assert json.loads((tmp_path / "out" / "build.json").read_text())["bitrate"] == 1000000
    assert (tmp_path / "fw" / "build_config.h").exists()


def test_cli_and_wizard(tmp_path, monkeypatch, capsys):
    args = ["--config", str(tmp_path / "a.yaml"), "--out", str(tmp_path / "o"), "--firmware-dir", str(tmp_path / "fw")]
    assert build.main(["--check"]) == 0
    assert build.main(["--add", "holley", "--add", "megasquirt", "--can", "box"] + args) == 2
    assert build.main(["--add", "rusefi", "--can", "sim", "--dry-run"] + args) == 0
    assert not (tmp_path / "a.yaml").exists()
    answers = iter(["megasquirt, obd2-elm327", "0x5E8", "auto", "3", "y"])
    monkeypatch.setattr("builtins.input", lambda prompt="": next(answers))
    assert build.main(args) == 0
    cfg = yaml.safe_load((tmp_path / "a.yaml").read_text())
    assert [s["connector"] for s in cfg["engine"]["sources"]] == ["megasquirt", "obd2-elm327"]
    assert cfg["can"]["backend"] == "sim" and cfg["box"]["url"] == "sim"
    assert "megasquirt" in capsys.readouterr().out
