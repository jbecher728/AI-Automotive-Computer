"""The AI-facing layer: tools, policy, confirmations, the moving guard, the MCP server."""

import asyncio
import copy
import json

import pytest

from aac import config
from aac.car import Car
from aac.engine import DemoEngine, NoEngine
from aac.server import build_server
from aac.sim import SimBox


class FixedSpeed(DemoEngine):
    def __init__(self, box, mph):
        super().__init__(box)
        self.mph = mph

    def summary(self):
        return {"rpm": 1500, "speed_mph": self.mph}


@pytest.fixture
def setup(tmp_path):
    cfg = copy.deepcopy(config.DEFAULTS)
    cfg["audit_log"] = str(tmp_path / "audit.jsonl")
    box = SimBox(clock=lambda: 0)
    car = Car(cfg, box=box, engine=DemoEngine(box), sleep=lambda s: box.advance(int(s * 1000)))
    return car, box, tmp_path


def test_status_lists_channels_by_role(setup):
    car, _, _ = setup
    st = car.car_status()
    assert st["ok"] and not st["engine_running"]
    assert {c["role"] for c in st["channels"]} >= {"ignition", "starter", "lock"}
    assert "starter" not in [c["name"] for c in car.list_controls()["controls"]]


def test_start_needs_confirmation(setup):
    car, box, _ = setup
    r = car.start_engine()
    assert not r["ok"] and r["needs_confirmation"]
    assert not box.relays.get("ignition")


def test_start_and_stop(setup):
    car, box, _ = setup
    r = car.start_engine(confirm=True)
    assert r["ok"], r
    assert box.engine_on
    assert car.stop_engine(confirm=True)["ok"]
    box.advance(50)
    assert not box.engine_on


def test_start_that_fails_reports_failure(setup):
    car, box, _ = setup
    box.will_start = False
    r = car.start_engine(confirm=True)
    assert not r["ok"] and "did not start" in r["error"]
    assert not box.relays["ignition"]


def test_remote_start_can_be_disabled(setup):
    car, _, _ = setup
    car.policy["allow_remote_start"] = False
    assert "turned off" in car.start_engine(confirm=True)["error"]


def test_moving_guard_blocks_ignition(setup):
    car, box, _ = setup
    car.engine = FixedSpeed(box, 35)
    assert "moving" in car.start_engine(confirm=True)["error"]
    assert "moving" in car.set_control("ignition", True)["error"]
    assert car.set_control("lights", True)["ok"]  # non-ignition controls still work


def test_shortcuts(setup):
    car, box, _ = setup
    assert car.lock_doors()["ok"] and box.relays["lock"]
    assert car.unlock_doors()["ok"] and box.relays["unlock"] is False  # dead time after lock release
    box.advance(100)
    assert box.relays["unlock"]
    assert car.move_windows("up", 2)["ok"]
    assert not car.move_windows("sideways")["ok"]
    assert car.headlights(True)["ok"] and box.relays["lights"]
    assert "no horn" in car.honk()["error"]


def test_starter_unreachable_through_generic_tools(setup):
    car, box, _ = setup
    assert not car.set_control("starter", True)["ok"]
    assert not car.press_control("starter", 2)["ok"]
    assert not box.relays.get("starter")


def test_emergency_stop(setup):
    car, box, _ = setup
    car.headlights(True)
    car.wipers(True)
    assert car.emergency_stop()["ok"]
    assert not any(box.relays.values())


def test_audit_log(setup):
    car, _, tmp = setup
    car.lock_doors()
    car.start_engine(confirm=True)
    lines = [json.loads(x) for x in (tmp / "audit.jsonl").read_text().splitlines()]
    assert [e["tool"] for e in lines] == ["lock_doors", "start_engine"]


def test_engine_data_and_codes(setup):
    car, _, _ = setup
    assert car.read_engine_data(["rpm"])["data"][0]["name"] == "rpm"
    assert car.read_fault_codes()["codes"]
    assert car.clear_fault_codes()["needs_confirmation"]


def test_no_engine_adapter(setup):
    car, _, _ = setup
    car.engine = NoEngine()
    assert not car.read_engine_data()["ok"]
    assert "engine_data" not in car.car_status()


def test_mcp_server_exposes_tools_and_calls_them(setup):
    car, box, _ = setup
    mcp = build_server(car)

    async def go():
        tools = {t.name for t in await mcp.list_tools()}
        assert {"car_status", "start_engine", "emergency_stop", "lock_doors", "read_engine_data"} <= tools
        await mcp.call_tool("headlights", {"on": True})

    asyncio.run(go())
    assert box.relays["lights"]
