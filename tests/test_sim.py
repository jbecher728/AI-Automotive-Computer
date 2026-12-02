"""The Python port of the safety logic must behave like firmware/aac_esp32/logic.h.
These mirror firmware/test/test_logic.cpp scenario for scenario."""

from aac.sim import DEFAULT_CHANNELS, PH_CRANK, PH_FAILED, PH_IDLE, PH_RUNNING, CarLogic, Timing


def fresh():
    pins = {}
    c = CarLogic(DEFAULT_CHANNELS[:7], Timing(), lambda n, on: pins.__setitem__(n, on))
    c.begin(0)
    c.sense(12.4, False, False)
    return c, pins


def run(c, a, b):
    for t in range(a, b + 1, 10):
        c.tick(t)


def test_boot_all_off():
    _, pins = fresh()
    assert not any(pins.values())


def test_pulse_clamps_and_releases():
    c, pins = fresh()
    assert c.pulse("lock", 99999, 100)[0]
    run(c, 100, 690)
    assert pins["lock"]
    run(c, 700, 720)
    assert not pins["lock"]


def test_set_on_momentary_is_a_press_not_a_latch():
    c, pins = fresh()
    assert c.set("window_up", True, 0)[0]
    run(c, 0, 8100)
    assert not pins["window_up"]


def test_partners_never_together():
    c, pins = fresh()
    c.pulse("window_up", 5000, 0)
    c.pulse("window_down", 2000, 20)
    assert not pins["window_up"] and not pins["window_down"]
    c.tick(60)
    assert not pins["window_down"]
    c.tick(100)
    assert pins["window_down"] and not pins["window_up"]


def test_starter_not_directly_drivable():
    c, pins = fresh()
    assert not c.set("starter", True, 0)[0]
    assert not c.pulse("starter", 500, 0)[0]
    assert not pins["starter"]


def test_start_sequence():
    c, pins = fresh()
    assert c.start(1000)[0]
    assert pins["ignition"] and not pins["starter"]
    run(c, 1000, 2990)
    assert not pins["starter"]
    run(c, 3000, 3010)
    assert pins["starter"] and c.phase == PH_CRANK
    run(c, 3020, 4510)
    assert not pins["starter"]
    c.sense(14.1, False, False)
    c.tick(4600)
    assert c.phase == PH_RUNNING
    assert not c.start(5000)[0]


def test_failed_start_and_cooldown():
    c, pins = fresh()
    c.start(0)
    run(c, 0, 9000)
    assert c.phase == PH_FAILED and not pins["ignition"]
    assert not c.start(9100)[0]
    assert c.start(15100)[0]


def test_stall_switches_ignition_off():
    c, pins = fresh()
    c.start(0)
    run(c, 0, 3600)
    c.sense(14.0, False, False)
    c.tick(3700)
    c.sense(11.9, False, False)
    run(c, 3710, 8000)
    assert pins["ignition"]
    run(c, 8010, 8800)
    assert not pins["ignition"] and c.phase == PH_IDLE


def test_run_timeout_and_keepalive():
    c, pins = fresh()
    c.set("ignition", True, 0)
    c.tick(600000)
    assert c.keepalive(600000)[0]
    c.tick(900000)
    assert pins["ignition"]
    c.tick(1500000)
    assert not pins["ignition"]


def test_inhibit():
    c, pins = fresh()
    c.set("lights", True, 0)
    c.start(0)
    c.sense(12.4, False, True)
    assert not c.set("lock", True, 10)[0]
    assert c.set("lights", False, 10)[0]
    c.tick(20)
    assert c.phase == PH_IDLE and not pins["starter"]


def test_estop():
    c, pins = fresh()
    c.set("lights", True, 0)
    c.start(0)
    run(c, 0, 2100)
    assert pins["starter"]
    c.estop()
    assert not any(pins.values())


def test_crank_capped_by_starter_max():
    pins = {}
    c = CarLogic(DEFAULT_CHANNELS[:7], Timing(crank_ms=10000), lambda n, on: pins.__setitem__(n, on))
    c.begin(0)
    c.sense(12.4, False, False)
    c.start(0)
    run(c, 0, 4990)
    assert pins["starter"]
    run(c, 5000, 5100)
    assert not pins["starter"]


def test_moving_blocks_start_and_ignition():
    c, pins = fresh()
    c.sense_speed(True, 30.0)
    assert not c.start(0)[0]
    assert not c.set("ignition", True, 0)[0]
    assert not pins["ignition"]
    assert c.set("lights", True, 0)[0]
    assert c.set("ignition", False, 0)[0]
    c.sense_speed(True, 1.0)
    assert c.set("ignition", True, 0)[0]
    c.set("ignition", False, 0)
    c.sense_speed(False, 30.0)
    assert c.start(0)[0]
