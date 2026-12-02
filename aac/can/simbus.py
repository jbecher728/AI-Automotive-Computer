"""A simulated car bus: periodic traffic, a body module, and two OBD-II ECUs.

The traffic is made up but shaped like a real car's, so the capture, ID-table,
diff and DBC tools have something realistic to chew on:

    0x0C9  every 10 ms   engine rpm * 4, big-endian, bytes 0-1
    0x1F5  every 50 ms   rolling counter in byte 0 (noise, like a real checksum/counter)
    0x2A5  every 100 ms  body status: byte 0 doors locked, byte 1 lights on
    0x3E9  every 20 ms   vehicle speed km/h * 100, big-endian, bytes 2-3

    0x2A0  [01] lock, [02] unlock     (the body module listens for these)
    0x2A6  [01] lights on, [00] off

    0x7E8  engine ECU: OBD-II services 01, 03, 04, 09 (VIN)
    0x7E9  transmission ECU: answers 01 00 only

sim.speed_kph sets the speed; with a SimBox attached, rpm follows its engine.
"""

from __future__ import annotations

import threading
import time

from . import LocalCan, policy_from_cfg
from .core import CanFrame

SIM_CFG = {
    "tx_enabled": True,
    "obd_enabled": True,
    "max_frames_per_sec": 50,
    "raw_tx_allow": ["0x2A0", "0x2A6"],
    "actions": {
        "can_lock": {"role": "lock", "id": "0x2A0", "data": "01", "repeat": 3, "interval_ms": 20},
        "can_unlock": {"role": "unlock", "id": "0x2A0", "data": "02", "repeat": 3, "interval_ms": 20},
        "can_lights_on": {"role": "lights", "id": "0x2A6", "data": "01"},
        "can_lights_off": {"role": "lights", "id": "0x2A6", "data": "00"},
    },
    "speed": {"id": "0x3E9", "start_byte": 2, "n_bytes": 2, "big_endian": True, "scale": 0.01, "kph": True},
}

VIN = "1J4FJ68S0RC123456"
SUPPORTED_01 = [0x04, 0x05, 0x0C, 0x0D, 0x0F, 0x11, 0x1F, 0x2F, 0x42]


class SimCarBus(LocalCan):
    name = "sim"

    def __init__(self, box=None, fake_clock: bool = False, cfg: dict | None = None):
        self.t = 0
        self.box = box
        self.speed_kph = 0.0
        self.locked = False
        self.lights = False
        self.dtcs = [(0x03, 0x01), (0x04, 0x20)]  # P0301, P0420
        self.engine_on_sim = False
        self.counter = 0
        self.queue: list[tuple[int, CanFrame]] = []
        self.mf: dict[int, dict] = {}  # ECU id -> pending multi-frame answer
        self.next_due = {0x0C9: 0, 0x1F5: 0, 0x2A5: 0, 0x3E9: 0}
        self.emulators: list = []  # (decoder, values, next_due): aftermarket ECUs broadcasting on this bus
        pol, actions, speed = policy_from_cfg(cfg or SIM_CFG)
        super().__init__(pol, actions, speed, clock=(lambda: self.t) if fake_clock else None)
        if not fake_clock:
            self.t = self._clock_real()
            self._clock = lambda: self.t
            threading.Thread(target=self._run, daemon=True).start()
        if box is not None:
            box.speed_source = self._speed_for_box

    @staticmethod
    def _clock_real() -> int:
        return int(time.monotonic() * 1000)

    # ---- time ---------------------------------------------------------------------
    def advance(self, ms: int, step: int = 1) -> None:
        for _ in range(0, ms, step):
            self._step(step)

    def _wait(self, ms: int) -> None:
        if self.fake:
            self.advance(ms)
        else:
            time.sleep(ms / 1000)

    def _run(self) -> None:
        while True:
            time.sleep(0.002)
            now = self._clock_real()
            self._step(max(1, now - self.t))

    def _step(self, dt: int) -> None:
        with self.lock:
            self.t += dt
 
            self._periodic()
            self._emulated()
            due = [q for q in self.queue if q[0] <= self.t]
            self.queue = [q for q in self.queue if q[0] > self.t]
            for _, f in due:
                self.core.on_frame(f, self.t)
            self.core.tick(self.t)

    def _speed_for_box(self):
        with self.lock:
            return self.core.speed_known(self.t), self.core.speed_mph

    # ---- the pretend car ------------------------------------------------------------
    @property
    def engine_on(self) -> bool:
        return bool(getattr(self.box, "engine_on", False)) if self.box is not None else self.engine_on_sim

    def _emit(self, fid: int, data: bytes, delay: int = 0) -> None:
        self.queue.append((self.t + delay, CanFrame(fid, bytes(data))))

    def _periodic(self) -> None:
        rpm = 0 if not self.engine_on else 720 + (self.t // 100) % 30
        speed = int(self.speed_kph * 100)
        sched = {
            0x0C9: (10, bytes([(rpm * 4) >> 8, (rpm * 4) & 0xFF, 0, 0, 0, 0, 0, 0])),
            0x1F5: (50, bytes([self.counter & 0xFF, 0x20, 0, 0])),
            0x2A5: (100, bytes([int(self.locked), int(self.lights), 0, 0])),
            0x3E9: (20, bytes([0, 0, (speed >> 8) & 0xFF, speed & 0xFF, 0, 0, 0, 0])),
        }
        for fid, (period, data) in sched.items():
            if self.t >= self.next_due[fid]:
                self.next_due[fid] = self.t + period
                if fid == 0x1F5:
                    self.counter += 1
                self._emit(fid, data)

    def emulate(self, decoder, values: dict, period_ms: int = 20) -> None:
        """Make an aftermarket ECU (a connector's decoder) broadcast on the simulated bus.
        rpm follows the simulated engine and speed_mph follows speed_kph."""
        with self.lock:
            self.emulators.append([decoder, dict(values), 0, period_ms])

    def _emulated(self) -> None:
        for em in self.emulators:
            decoder, values, due, period = em
            if self.t < due:
                continue
            em[2] = self.t + period
            v = dict(values)
            if "rpm" in v:
                v["rpm"] = v["rpm"] if self.engine_on else 0
            if "speed_mph" in v:
                v["speed_mph"] = round(self.speed_kph * 0.621371, 1)
            for f in decoder.encode(v):
                self.queue.append((self.t, f))

    def _write(self, f: CanFrame) -> bool:
        """A frame the tester (us) put on the bus: the car reacts."""
        d = f.data
        if f.id == 0x2A0 and d:
            if d[0] == 1:
                self.locked = True
            elif d[0] == 2:
                self.locked = False
        elif f.id == 0x2A6 and d:
            self.lights = bool(d[0] & 1)
        elif f.id in (0x7DF, 0x7E0, 0x7E1) and d and d[0] >> 4 == 0:
            req = d[1:1 + (d[0] & 0x0F)]
            if f.id in (0x7DF, 0x7E0):
                self._answer(0x7E8, self._engine_ecu(req))
            if f.id in (0x7DF, 0x7E1) and bytes(req) == b"\x01\x00":
                self._answer(0x7E9, bytes([0x41, 0x00, 0x18, 0x00, 0x00, 0x00]), delay=4)
        elif f.id in (0x7E0, 0x7E1) and d and d[0] == 0x30:  # flow control from the tester
            ecu = f.id + 8
            if ecu in self.mf:
                self._send_consecutive(ecu)
        return True

    def _engine_ecu(self, req: bytes) -> bytes | None:
        if not req:
            return None
        svc = req[0]
        if svc == 0x01 and len(req) >= 2:
            pid = req[1]
            if pid % 0x20 == 0 and pid <= 0xE0:  # "which PIDs do you support" bitmaps
                bits = 0
                for p in SUPPORTED_01:
                    if pid < p <= pid + 0x20:
                        bits |= 1 << (pid + 32 - p)
                if any(p > pid + 0x20 for p in SUPPORTED_01):
                    bits |= 1  # the next range exists
                if pid and not any(pid < p for p in SUPPORTED_01):
                    return None
                return bytes([0x41, pid]) + bits.to_bytes(4, "big")
            on = self.engine_on
            values = {
                0x04: [55 if on else 0],
                0x05: [128 if on else 62],
                0x0C: list(((720 * 4 if on else 0)).to_bytes(2, "big")),
                0x0D: [int(self.speed_kph)],
                0x0F: [75],
                0x11: [5 if on else 0],
                0x1F: [0, 90 if on else 0],
                0x2F: [158],
                0x42: list((14100 if on else 12500).to_bytes(2, "big")),
            }
            return bytes([0x41, pid] + values[pid]) if pid in values else None  # unsupported: silence
        if svc == 0x03:
            out = [0x43, len(self.dtcs)]
            for hi, lo in self.dtcs:
                out += [hi, lo]
            return bytes(out)
        if svc == 0x04:
            self.dtcs = []
            return bytes([0x44])
        if svc == 0x09 and len(req) >= 2 and req[1] == 0x02:
            return bytes([0x49, 0x02, 0x01]) + VIN.encode()
        return bytes([0x7F, svc, 0x11])  # service not supported

    def _answer(self, ecu: int, payload: bytes | None, delay: int = 2) -> None:
        if payload is None:
            return
        if len(payload) <= 7:
            self._emit(ecu, bytes([len(payload)]) + payload + bytes(7 - len(payload)), delay)
            return
        n = len(payload)
        self._emit(ecu, bytes([0x10 | (n >> 8), n & 0xFF]) + payload[:6], delay)
        self.mf[ecu] = {"rest": payload[6:], "sn": 1}

    def _send_consecutive(self, ecu: int) -> None:
        st = self.mf.pop(ecu)
        rest, sn, delay = st["rest"], st["sn"], 1
        while rest:
            chunk, rest = rest[:7], rest[7:]
            self._emit(ecu, bytes([0x20 | sn]) + chunk + bytes(7 - len(chunk)), delay)
            sn = (sn + 1) & 0x0F
            delay += 1
