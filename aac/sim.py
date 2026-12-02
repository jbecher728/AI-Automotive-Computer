"""A simulated relay box and car, so everything runs with no hardware.

`CarLogic` is a line-for-line port of firmware/aac_esp32/logic.h. Keep the two in
step: tests/test_sim.py runs the same scenarios as firmware/test/test_logic.cpp.
`SimBox` wraps it with a pretend engine and battery and answers exactly like the
ESP32's HTTP API does.
"""

from __future__ import annotations

import copy
import threading
import time
from dataclasses import dataclass, field

LATCH, MOMENTARY = "latch", "momentary"

# Same order as `enum Role` in logic.h; the ESP32 reports roles as these numbers.
ROLES = ["other", "ignition", "starter", "accessory", "lock", "unlock", "window_up",
         "window_down", "lights", "wipers", "horn", "trunk"]


@dataclass
class Channel:
    name: str
    pin: int
    kind: str
    max_ms: int
    role: str
    partner: str | None = None


@dataclass
class Timing:
    prime_ms: int = 2000
    crank_ms: int = 1500
    verify_ms: int = 4000
    cooldown_ms: int = 15000
    run_timeout_ms: int = 15 * 60 * 1000
    stall_ms: int = 5000
    deadtime_ms: int = 80
    run_volts: float = 13.2
    moving_mph: float = 2.0


# Matches the default table in firmware/aac_esp32/config.h.
DEFAULT_CHANNELS = [
    Channel("ignition", 16, LATCH, 0, "ignition"),
    Channel("starter", 17, MOMENTARY, 3000, "starter"),
    Channel("lock", 18, MOMENTARY, 600, "lock", "unlock"),
    Channel("unlock", 19, MOMENTARY, 600, "unlock", "lock"),
    Channel("window_up", 21, MOMENTARY, 8000, "window_up", "window_down"),
    Channel("window_down", 22, MOMENTARY, 8000, "window_down", "window_up"),
    Channel("lights", 23, LATCH, 0, "lights"),
    Channel("wipers", 25, LATCH, 0, "wipers"),
]

PH_IDLE, PH_PRIME, PH_CRANK, PH_VERIFY, PH_RUNNING, PH_FAILED = (
    "idle", "priming", "cranking", "verifying", "running", "failed")
INHIBIT_MSG = "inhibit input is active (service/valet switch); commands refused"
MOVING_MSG = "refused: the car is moving"
STARTER_MSG = "the starter is only driven by the start sequence; use start"


def _due(now: int, at: int) -> bool:
    return now - at >= 0


@dataclass
class _State:
    on: bool = False
    pending_on: bool = False
    off_at: int = 0
    pending_at: int = 0


@dataclass
class CarLogic:
    channels: list[Channel]
    timing: Timing
    write: callable = lambda name, on: None
    st: list[_State] = field(default_factory=list)

    def begin(self, now: int) -> None:
        self.st = [_State() for _ in self.channels]
        for c in self.channels:
            self.write(c.name, False)
        self.phase = PH_IDLE
        self.phase_at = 0
        self.last_start_at = now - self.timing.cooldown_ms
        self.ign_off_at = 0
        self.ign_timed = False
        self.lost_at = 0
        self.battery_v = 0.0
        self.run_sense = False
        self.inhibit = False
        self.last_event = "boot"
        self.speed_known = False
        self.speed_mph = 0.0

    # inputs
    def sense(self, battery_v: float, run_sense: bool, inhibit: bool) -> None:
        self.battery_v, self.run_sense, self.inhibit = battery_v, run_sense, inhibit

    def sense_speed(self, known: bool, mph: float) -> None:
        self.speed_known, self.speed_mph = known, mph

    def moving(self) -> bool:
        return self.speed_known and self.speed_mph > self.timing.moving_mph

    def engine_running(self) -> bool:
        return self.run_sense or self.battery_v >= self.timing.run_volts

    # commands
    def set(self, name: str, on: bool, now: int):
        i = self.find(name)
        if i < 0:
            return False, "no such channel"
        if not on:
            self._off(i)
            if self.channels[i].role == "ignition":
                self._abort_start("ignition switched off")
            return True, "off"
        if self.inhibit:
            return False, INHIBIT_MSG
        if self.channels[i].role == "starter":
            return False, STARTER_MSG
        if self.channels[i].role in ("ignition", "accessory") and self.moving():
            return False, MOVING_MSG
        if self.channels[i].kind == MOMENTARY:
            return self.pulse(name, self.channels[i].max_ms, now)
        self._engage(i, 0, now)
        if self.channels[i].role == "ignition":
            self._arm_ignition_timer(now)
        return True, "on"

    def pulse(self, name: str, ms: int, now: int):
        i = self.find(name)
        if i < 0:
            return False, "no such channel"
        if self.inhibit:
            return False, INHIBIT_MSG
        if self.channels[i].role == "starter":
            return False, STARTER_MSG
        if ms <= 0:
            return False, "pulse length must be above 0 ms"
        if self.channels[i].role in ("ignition", "accessory") and self.moving():
            return False, MOVING_MSG
        if self.channels[i].max_ms and ms > self.channels[i].max_ms:
            ms = self.channels[i].max_ms
        self._engage(i, ms, now)
        return True, "pulsing"

    def start(self, now: int):
        if self.inhibit:
            return False, INHIBIT_MSG
        ign, sta = self._by_role("ignition"), self._by_role("starter")
        if ign < 0 or sta < 0:
            return False, "no ignition or starter channel configured"
        if self.phase in (PH_PRIME, PH_CRANK, PH_VERIFY):
            return False, "a start is already in progress"
        if self.moving():
            return False, MOVING_MSG
        if self.engine_running():
            return False, "engine already running"
        if not _due(now, self.last_start_at + self.timing.cooldown_ms):
            return False, "starter cooling down; wait and try again"
        self.last_start_at = now
        if not self.st[ign].on:
            self._engage(ign, 0, now)
            self._arm_ignition_timer(now)
        self.phase = PH_PRIME
        self.phase_at = now + self.timing.prime_ms
        self.last_event = "start requested"
        return True, "starting"

    def stop(self):
        for role in ("starter", "ignition", "accessory"):
            i = self._by_role(role)
            if i >= 0:
                self._off(i)
        self.phase = PH_IDLE
        self.ign_timed = False
        self.last_event = "stopped"
        return True, "engine stopped"

    def keepalive(self, now: int):
        if not self.ign_timed:
            return False, "ignition is not on a remote timer"
        self.ign_off_at = now + self.timing.run_timeout_ms
        return True, "run timer extended"

    def estop(self) -> None:
        for i in range(len(self.channels)):
            self._off(i)
        self.phase = PH_IDLE
        self.ign_timed = False
        self.last_event = "EMERGENCY STOP"

    # the clock
    def tick(self, now: int) -> None:
        for i, s in enumerate(self.st):
            if s.pending_on and _due(now, s.pending_at):
                s.pending_on = False
                s.on = True
                self.write(self.channels[i].name, True)
            if (s.on or s.pending_on) and s.off_at and _due(now, s.off_at):
                self._off(i)
        if self.inhibit and self.phase in (PH_PRIME, PH_CRANK, PH_VERIFY):
            self._abort_start("inhibit input went active")
        self._step_start(now)
        ign = self._by_role("ignition")
        if ign >= 0 and self.st[ign].on and self.ign_timed and _due(now, self.ign_off_at):
            self.stop()
            self.last_event = "remote run time expired"

    # reporting
    def is_on(self, i: int) -> bool:
        return self.st[i].on

    def ms_left(self, i: int, now: int) -> int:
        s = self.st[i]
        if not s.on or not s.off_at or _due(now, s.off_at):
            return 0
        return s.off_at - now

    def run_seconds_left(self, now: int) -> int:
        if not self.ign_timed or _due(now, self.ign_off_at):
            return 0
        return (self.ign_off_at - now) // 1000

    def find(self, name: str) -> int:
        for i, c in enumerate(self.channels):
            if c.name == name:
                return i
        return -1

    # internals
    def _by_role(self, role: str) -> int:
        for i, c in enumerate(self.channels):
            if c.role == role:
                return i
        return -1

    def _off(self, i: int) -> None:
        s = self.st[i]
        s.on = s.pending_on = False
        s.off_at = 0
        self.write(self.channels[i].name, False)

    def _engage(self, i: int, ms: int, now: int) -> None:
        c = self.channels[i]
        p = self.find(c.partner) if c.partner else -1
        partner_was_on = p >= 0 and (self.st[p].on or self.st[p].pending_on)
        if p >= 0:
            self._off(p)
        s = self.st[i]
        on_at = now + self.timing.deadtime_ms if partner_was_on else now
        if partner_was_on:
            s.pending_on, s.pending_at, s.on = True, on_at, False
        elif not s.on:
            s.on = True
            self.write(c.name, True)
        if ms:
            s.off_at = on_at + ms
        elif c.kind == LATCH and c.max_ms:
            s.off_at = on_at + c.max_ms
        else:
            s.off_at = 0

    def _arm_ignition_timer(self, now: int) -> None:
        self.ign_timed = True
        self.ign_off_at = now + self.timing.run_timeout_ms

    def _abort_start(self, why: str) -> None:
        sta = self._by_role("starter")
        if sta >= 0:
            self._off(sta)
        if self.phase not in (PH_IDLE, PH_RUNNING):
            self.phase = PH_IDLE
            self.last_event = why
        if self.phase == PH_RUNNING and why == "ignition switched off":
            self.phase = PH_IDLE
            self.ign_timed = False

    def _step_start(self, now: int) -> None:
        ign, sta = self._by_role("ignition"), self._by_role("starter")
        if ign < 0 or sta < 0:
            return
        t = self.timing
        if self.phase == PH_PRIME:
            if _due(now, self.phase_at):
                crank = t.crank_ms
                if self.channels[sta].max_ms and crank > self.channels[sta].max_ms:
                    crank = self.channels[sta].max_ms
                self._engage(sta, crank, now)
                self.phase = PH_CRANK
                self.phase_at = now + crank
                self.last_event = "cranking"
        elif self.phase == PH_CRANK:
            if self.run_sense or _due(now, self.phase_at):
                self._off(sta)
                self.phase = PH_VERIFY
                self.phase_at = now + t.verify_ms
        elif self.phase == PH_VERIFY:
            if self.engine_running():
                self.phase = PH_RUNNING
                self.lost_at = 0
                self.last_event = "engine started"
            elif _due(now, self.phase_at):
                self._off(ign)
                self.ign_timed = False
                self.phase = PH_FAILED
                self.last_event = "did not start; ignition switched off"
        elif self.phase == PH_RUNNING:
            if not self.st[ign].on:
                self.phase = PH_IDLE
                return
            if self.engine_running():
                self.lost_at = 0
                return
            if not self.lost_at:
                self.lost_at = now or 1
            elif _due(now, self.lost_at + t.stall_ms):
                self.stop()
                self.last_event = "engine stalled; ignition switched off"


class SimBox:
    """Answers like the ESP32 API, backed by CarLogic and a pretend car.

    The pretend engine catches after 800 ms of cranking (set `will_start=False`
    to make it refuse), charges at 14.1 V while running and dies when the
    ignition goes off. `clock` is milliseconds; tests pass a fake one and call
    `advance()`. Without a fake clock a background thread keeps time.
    """

    def __init__(self, channels=None, timing=None, clock=None, will_start=True):
        self.relays: dict[str, bool] = {}
        self.logic = CarLogic(copy.deepcopy(list(channels or DEFAULT_CHANNELS)), timing or Timing(), self._write)
        self.will_start = will_start
        self.engine_on = False
        self.crank_ms = 0
        self.inhibit = False
        self.speed_source = None
        self._fake_clock = clock is not None
        self._now = clock if clock is not None else lambda: int(time.monotonic() * 1000)
        self._lock = threading.RLock()
        self._last = self._now()
        self._t0 = self._last
        self.logic.begin(self._last)
        self._sense()
        if not self._fake_clock:
            threading.Thread(target=self._run, daemon=True).start()

    # the pretend car
    def _write(self, name: str, on: bool) -> None:
        self.relays[name] = on

    def _role_on(self, role: str) -> bool:
        i = self.logic._by_role(role)
        return i >= 0 and self.logic.is_on(i)

    def _sense(self) -> None:
        if self._role_on("starter"):
            volts = 10.4
        elif self.engine_on:
            volts = 14.1
        else:
            volts = 12.5
        self.logic.sense(volts, False, self.inhibit)
        # A simulated CAN bus (aac/can/simbus.py) plugs vehicle speed in here, like
        # the firmware feeds CanCore's decoded speed to CarLogic.
        if self.speed_source is not None:
            known, mph = self.speed_source()
            self.logic.sense_speed(known, mph)

    def _physics(self, dt: int) -> None:
        if not self._role_on("ignition"):
            self.engine_on = False
            self.crank_ms = 0
        elif self._role_on("starter"):
            self.crank_ms += dt
            if self.will_start and self.crank_ms >= 800:
                self.engine_on = True
        else:
            self.crank_ms = 0

    def advance(self, ms: int, step: int = 10) -> None:
        """Move a fake clock forward (tests)."""
        for _ in range(0, ms, step):
            self._step(step)

    def _step(self, dt: int) -> None:
        with self._lock:
            self._last += dt
            self._physics(dt)
            self._sense()
            self.logic.tick(self._last)

    def _run(self) -> None:
        while True:
            time.sleep(0.02)
            now = self._now()
            self._step(max(1, now - self._last))

    def _t(self) -> int:
        return self._last

    @staticmethod
    def _reply(result):
        ok, msg = result
        return {"ok": True, "message": msg} if ok else {"ok": False, "error": msg}

    # the API, same shape as the ESP32's JSON
    def status(self) -> dict:
        with self._lock:
            now, lg = self._t(), self.logic
            return {
                "ok": True, "firmware": "sim", "uptime_s": (now - self._t0) // 1000,
                "battery_v": round(lg.battery_v, 2), "engine_running": lg.engine_running(),
                "start_phase": lg.phase, "remote_run_seconds_left": lg.run_seconds_left(now),
                "inhibited": lg.inhibit, "last_event": lg.last_event, "wifi_rssi": 0,
                "speed_mph": round(lg.speed_mph, 1) if lg.speed_known else None, "can_actions": [],
                "channels": [
                    {"name": c.name, "kind": c.kind, "role": ROLES.index(c.role), "max_ms": c.max_ms,
                     "on": lg.is_on(i), "ms_left": lg.ms_left(i, now)}
                    for i, c in enumerate(lg.channels)
                ],
            }

    def set(self, ch: str, on: bool) -> dict:
        with self._lock:
            return self._reply(self.logic.set(ch, on, self._t()))

    def pulse(self, ch: str, ms: int) -> dict:
        with self._lock:
            return self._reply(self.logic.pulse(ch, int(ms), self._t()))

    def start(self) -> dict:
        with self._lock:
            return self._reply(self.logic.start(self._t()))

    def stop(self) -> dict:
        with self._lock:
            return self._reply(self.logic.stop())

    def keepalive(self) -> dict:
        with self._lock:
            return self._reply(self.logic.keepalive(self._t()))

    def estop(self) -> dict:
        with self._lock:
            self.logic.estop()
            return {"ok": True, "message": "all relays off"}
