"""Line-for-line port of firmware/aac_esp32/can_logic.h.

Used by the simulated car bus and by the python-can backend (a CAN adapter
plugged into the computer instead of the ESP32), so both follow the same rules
as the box: listen-only unless tx_enabled, raw frames only to allow-listed IDs,
a rate limit, inhibit, named actions, ISO-TP for OBD-II. Keep the two in step:
tests/test_can_core.py mirrors firmware/test/test_can.cpp.
"""

from __future__ import annotations

from dataclasses import dataclass, field

LISTEN_ONLY_MSG = "CAN transmit is off (tx_enabled false): listen-only"
INHIBIT_MSG = "inhibit input is active (service/valet switch); commands refused"

ISO_IDLE, ISO_WAIT, ISO_RECV, ISO_DONE, ISO_TIMEOUT, ISO_ERROR = (
    "idle", "waiting", "receiving", "done", "timeout", "error")


@dataclass
class CanFrame:
    id: int
    data: bytes = b""
    ext: bool = False
    ms: int = 0
    seq: int = 0

    @property
    def len(self) -> int:
        return len(self.data)

    def id_hex(self) -> str:
        return f"{self.id:08X}" if self.ext else f"{self.id:03X}"


@dataclass
class CanAction:
    name: str
    role: str
    id: int
    data: bytes
    ext: bool = False
    repeat: int = 1
    interval_ms: int = 0


@dataclass
class SpeedSignal:
    id: int = 0            # 0 = none
    ext: bool = False
    start_byte: int = 0
    n_bytes: int = 2
    big_endian: bool = True
    scale: float = 0.01
    offset: float = 0.0
    kph: bool = True
    id_mask: int = 0xFFFFFFFF  # ID bits that must match (Holley puts the ECU serial in the low bits)
    signed: bool = False


@dataclass
class CanPolicy:
    tx_enabled: bool = False
    obd_enabled: bool = True
    max_frames_per_sec: int = 50
    raw_allow: list[int] = field(default_factory=list)
    moving_mph: float = 2.0


@dataclass
class IdStat:
    id: int
    ext: bool
    data: bytes
    count: int
    last_ms: int
    period_ms: int = 0
    changed: int = 0


def _due(now: int, at: int) -> bool:
    return now - at >= 0


OBD_SERVICES = {0x01, 0x02, 0x03, 0x04, 0x06, 0x07, 0x09, 0x0A}


class CanCore:
    RING = 256
    MAX_IDS = 128
    ISOTP_MAX = 256
    SPEED_STALE_MS = 1000
    ISO_TIMEOUT_MS = 1000
    ISO_PENDING_MS = 5000

    def __init__(self, actions, speed: SpeedSignal, policy: CanPolicy, send):
        self.actions = list(actions)
        self.sp = speed
        self.pol = policy
        self.send = send  # callable(CanFrame) -> bool
        self.begin(0)

    def begin(self, now: int) -> None:
        self.seq = 0
        self.ring: list[CanFrame | None] = [None] * self.RING
        self.ids: list[IdStat] = []
        self.rx_count = self.tx_count = 0
        self.speed_mph = 0.0
        self.speed_at = 0
        self.speed_seen = False
        self.inhibit = False
        self.tokens = self.pol.max_frames_per_sec
        self.token_at = now
        self.pending = {a.name: [0, 0] for a in self.actions}  # name -> [left, next_at]
        self.iso = ISO_IDLE
        self.iso_err = ""
        self.iso_ecu = 0
        self.iso_buf = bytearray()
        self.iso_len = 0

    def set_inhibit(self, on: bool) -> None:
        self.inhibit = on

    # receive
    def on_frame(self, f: CanFrame, now: int) -> None:
        self.seq += 1
        f = CanFrame(f.id, bytes(f.data[:8]), f.ext, now, self.seq)
        self.ring[self.seq % self.RING] = f
        self.rx_count += 1
        self._note_id(f, now)
        self._decode_speed(f, now)
        self._iso_rx(f, now)

    def frame_by_seq(self, s: int) -> CanFrame | None:
        if s <= 0 or s > self.seq:
            return None
        f = self.ring[s % self.RING]
        return f if f is not None and f.seq == s else None

    def frames_since(self, since: int, limit: int = 200) -> tuple[list[CanFrame], int]:
        first = max(since + 1, self.seq - self.RING + 1)
        out = []
        s = first
        while s <= self.seq and len(out) < limit:
            f = self.frame_by_seq(s)
            if f:
                out.append(f)
            s += 1
        return out, s - 1

    def clear_ids(self) -> None:
        self.ids = []

    # speed
    def speed_known(self, now: int) -> bool:
        return self.speed_seen and not _due(now, self.speed_at + self.SPEED_STALE_MS)

    def moving(self, now: int) -> bool:
        return self.speed_known(now) and self.speed_mph > self.pol.moving_mph

    # transmit
    def send_raw(self, f: CanFrame, now: int):
        if not self.pol.tx_enabled:
            return False, LISTEN_ONLY_MSG
        if self.inhibit:
            return False, INHIBIT_MSG
        if len(f.data) > 8:
            return False, "a classic CAN frame carries at most 8 bytes"
        if f.id > (0x1FFFFFFF if f.ext else 0x7FF) or f.id < 0:
            return False, "identifier out of range"
        if f.id not in self.pol.raw_allow:
            return False, "that ID is not in raw_tx_allow"
        if not self._take_token(now):
            return False, "CAN transmit rate limit reached; slow down"
        return (True, "sent") if self._transmit(f) else (False, "the CAN interface refused the frame")

    def action(self, name: str, now: int):
        a = self.find_action(name)
        if a is None:
            return False, "no such CAN action"
        if not self.pol.tx_enabled:
            return False, LISTEN_ONLY_MSG
        if self.inhibit:
            return False, INHIBIT_MSG
        if a.role == "starter":
            return False, "starter actions are never sent over CAN; use start"
        if a.role in ("ignition", "accessory") and self.moving(now):
            return False, "refused: the car is moving"
        self.pending[a.name] = [a.repeat or 1, now]
        self.tick(now)
        return True, "sending"

    def find_action(self, name: str) -> CanAction | None:
        return next((a for a in self.actions if a.name == name), None)

    # OBD-II over ISO-TP
    def obd_request(self, tx_id: int, ext: bool, req: bytes, now: int):
        if not self.pol.tx_enabled:
            return False, LISTEN_ONLY_MSG
        if not self.pol.obd_enabled:
            return False, "OBD-II requests are off (obd_enabled false)"
        if not 1 <= len(req) <= 7:
            return False, "an OBD request is 1 to 7 bytes"
        if req[0] not in OBD_SERVICES:
            return False, "only OBD-II services 01,02,03,04,06,07,09,0A are allowed"
        if req[0] == 0x04 and self.inhibit:
            return False, "inhibit input is active; clearing codes refused"
        if not self._obd_address(tx_id, ext):
            return False, "not an OBD-II request address (7DF, 7E0-7E7, 18DB33F1, 18DAxxF1)"
        if self.iso in (ISO_WAIT, ISO_RECV):
            return False, "an OBD request is already in progress"
        data = bytes([len(req)]) + bytes(req) + bytes(7 - len(req))
        self.iso_tx, self.iso_ext = tx_id, ext
        self.iso_ecu = 0
        self.iso_buf = bytearray()
        self.iso_len = self.iso_got = 0
        self.iso_err = ""
        if not self._transmit(CanFrame(tx_id, data, ext)):
            self.iso = ISO_ERROR
            self.iso_err = "the CAN interface refused the frame"
            return False, self.iso_err
        self.iso = ISO_WAIT
        self.iso_deadline = now + self.ISO_TIMEOUT_MS
        return True, "requested"

    def iso_data(self) -> bytes:
        return bytes(self.iso_buf[: self.iso_len])

    # clock
    def tick(self, now: int) -> None:
        for a in self.actions:
            p = self.pending[a.name]
            if not p[0] or not _due(now, p[1]):
                continue
            if self.inhibit:
                p[0] = 0
                continue
            if not self._take_token(now):
                continue
            self._transmit(CanFrame(a.id, bytes(a.data[:8]), a.ext))
            p[0] -= 1
            p[1] = now + a.interval_ms
        if self.iso in (ISO_WAIT, ISO_RECV) and _due(now, self.iso_deadline):
            self.iso = ISO_TIMEOUT
            self.iso_err = "no answer from the car (wrong bitrate, ignition off, or this PID isn't supported)"

    def pending_actions(self) -> int:
        return sum(p[0] for p in self.pending.values())

    # internals
    def _transmit(self, f: CanFrame) -> bool:
        ok = bool(self.send(f))
        if ok:
            self.tx_count += 1
        return ok

    @staticmethod
    def _obd_address(i: int, ext: bool) -> bool:
        if not ext:
            return i == 0x7DF or 0x7E0 <= i <= 0x7E7
        return i == 0x18DB33F1 or (i & 0xFFFF00FF) == 0x18DA00F1

    def _take_token(self, now: int) -> bool:
        cap = self.pol.max_frames_per_sec
        elapsed = now - self.token_at
        if elapsed > 0 and cap:
            add = elapsed * cap // 1000
            if add:
                self.tokens = min(cap, self.tokens + add)
                self.token_at = now
        if not self.tokens:
            return False
        self.tokens -= 1
        return True

    def _note_id(self, f: CanFrame, now: int) -> None:
        for s in self.ids:
            if s.id == f.id and s.ext == f.ext:
                gap = now - s.last_ms
                s.period_ms = gap if s.count == 1 else (s.period_ms * 7 + gap) // 8
                s.changed = sum(1 << b for b in range(len(f.data)) if b >= len(s.data) or s.data[b] != f.data[b])
                s.data = f.data
                s.count += 1
                s.last_ms = now
                return
        if len(self.ids) < self.MAX_IDS:
            self.ids.append(IdStat(f.id, f.ext, f.data, 1, now))

    def _decode_speed(self, f: CanFrame, now: int) -> None:
        sp = self.sp
        if not sp.id or ((f.id ^ sp.id) & sp.id_mask) or f.ext != sp.ext:
            return
        if sp.n_bytes not in (1, 2, 4) or sp.start_byte + sp.n_bytes > len(f.data):
            return
        chunk = f.data[sp.start_byte:sp.start_byte + sp.n_bytes]
        raw = int.from_bytes(chunk, "big" if sp.big_endian else "little", signed=sp.signed)
        v = raw * sp.scale + sp.offset
        if sp.kph:
            v *= 0.621371
        self.speed_mph = max(0.0, v)
        self.speed_at = now
        self.speed_seen = True

    def _iso_from_ecu(self, f: CanFrame) -> bool:
        if f.ext != self.iso_ext:
            return False
        if not self.iso_ext:
            if not 0x7E8 <= f.id <= 0x7EF:
                return False
            if self.iso_tx != 0x7DF and f.id != self.iso_tx + 8:
                return False
        else:
            if (f.id & 0xFFFFFF00) != 0x18DAF100:
                return False
            if self.iso_tx != 0x18DB33F1 and (f.id & 0xFF) != ((self.iso_tx >> 8) & 0xFF):
                return False
        return not self.iso_ecu or f.id == self.iso_ecu

    def _fc_id(self, ecu: int) -> int:
        return (0x18DA0000 | ((ecu & 0xFF) << 8) | 0xF1) if self.iso_ext else ecu - 8

    def _iso_rx(self, f: CanFrame, now: int) -> None:
        if self.iso not in (ISO_WAIT, ISO_RECV) or not f.data or not self._iso_from_ecu(f):
            return
        d = f.data
        pci = d[0] >> 4
        if pci == 0 and self.iso == ISO_WAIT:
            n = d[0] & 0x0F
            if not 1 <= n <= 7 or n + 1 > len(d):
                return
            if n >= 3 and d[1] == 0x7F and d[3] == 0x78:
                self.iso_deadline = now + self.ISO_PENDING_MS
                return
            self.iso_buf = bytearray(d[1:1 + n])
            self.iso_len = n
            self.iso_ecu = f.id
            self.iso = ISO_DONE
        elif pci == 1 and self.iso == ISO_WAIT:
            if len(d) < 8:
                return
            total = ((d[0] & 0x0F) << 8) | d[1]
            if total < 7 or total > self.ISOTP_MAX:
                self.iso = ISO_ERROR
                self.iso_err = "answer too long"
                return
            self.iso_buf = bytearray(d[2:8])
            self.iso_got = 6
            self.iso_len = total
            self.iso_sn = 1
            self.iso_ecu = f.id
            self._transmit(CanFrame(self._fc_id(f.id), bytes([0x30, 0, 0, 0, 0, 0, 0, 0]), self.iso_ext))
            self.iso = ISO_RECV
            self.iso_deadline = now + self.ISO_TIMEOUT_MS
        elif pci == 2 and self.iso == ISO_RECV:
            if (d[0] & 0x0F) != self.iso_sn:
                self.iso = ISO_ERROR
                self.iso_err = "ISO-TP frame out of sequence"
                return
            take = min(7, self.iso_len - self.iso_got, len(d) - 1)
            self.iso_buf += d[1:1 + take]
            self.iso_got += take
            self.iso_sn = (self.iso_sn + 1) & 0x0F
            self.iso_deadline = now + self.ISO_TIMEOUT_MS
            if self.iso_got >= self.iso_len:
                self.iso = ISO_DONE
