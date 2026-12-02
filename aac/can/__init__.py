"""CAN bus access, three ways, one interface.

    box        the ESP32 relay box's own CAN port (firmware enforces the rules)
    python-can a CAN adapter on this computer: SocketCAN (can0), CANable/slcan,
               PCAN, Kvaser, gs_usb... (aac/can/core.py enforces the same rules)
    sim        a simulated car bus with an engine ECU, a body module and a VIN

Every backend answers:
    status() actions() frames(since, limit) ids() clear_ids()
    send(id, data, ext) action(name) obd(request, tx, ext) speed_mph()
"""

from __future__ import annotations

import threading
import time

from .core import (ISO_DONE, ISO_RECV, ISO_WAIT, CanAction, CanCore, CanFrame, CanPolicy,
                   SpeedSignal)
from ..sim import ROLES


class CanError(Exception):
    pass


def _int(v) -> int:
    return int(v, 16) if isinstance(v, str) else int(v)


def _bytes(v) -> bytes:
    if isinstance(v, (bytes, bytearray)):
        return bytes(v)
    if isinstance(v, list):
        return bytes(_int(x) for x in v)
    return bytes.fromhex(str(v).replace(" ", ""))


def frame_dict(f: CanFrame) -> dict:
    return {"seq": f.seq, "ms": f.ms, "id": f.id_hex(), "ext": f.ext, "data": f.data.hex().upper()}


class NoCan:
    name = "none"

    def _off(self, *a, **k):
        raise CanError("no CAN bus configured (can.backend is 'none' in aac.yaml)")

    status = frames = ids = clear_ids = send = action = obd = _off

    def actions(self):
        return []

    def speed_mph(self):
        return None


# ---- the ESP32 box ----------------------------------------------------------------

class BoxCan:
    """The relay box's CAN port, through its HTTP API (firmware/aac_esp32)."""

    name = "box"

    def __init__(self, box):
        self.box = box

    def _call(self, method, path, **params):
        from ..box import BoxError
        try:
            r = self.box._call(method, f"can/{path}", **params)
        except BoxError as e:
            raise CanError(str(e)) from e
        return r

    def status(self):
        return self._call("GET", "status")

    def actions(self):
        st = self.box.status()
        return [{"name": a["name"], "role": ROLES[a["role"]] if 0 <= a["role"] < len(ROLES) else "other"}
                for a in st.get("can_actions", [])]

    def frames(self, since=0, limit=200):
        r = self._call("GET", "frames", since=since, max=limit)
        if not r.get("ok"):
            raise CanError(r.get("error", "frames failed"))
        frames = [CanFrame(int(i, 16), bytes.fromhex(d), bool(e), ms, seq) for seq, ms, i, e, d in r["frames"]]
        return {"last_seq": r["last_seq"], "next": r.get("next", r["last_seq"]), "dropped": r.get("dropped", 0),
                "frames": frames}

    def ids(self):
        return self._call("GET", "ids").get("ids", [])

    def clear_ids(self):
        return self._call("POST", "ids/clear")

    def send(self, id, data, ext=False):
        return self._call("POST", "send", id=f"{id:X}", data=bytes(data).hex(), ext=int(ext))

    def action(self, name):
        return self._call("POST", "action", name=name)

    def obd(self, request: bytes, tx=0x7DF, ext=False):
        r = self._call("POST", "obd", tx=f"{tx:X}", req=bytes(request).hex(), ext=int(ext))
        if not r.get("ok"):
            raise CanError(r.get("error", "OBD request failed"))
        return int(r["ecu"], 16), bytes.fromhex(r["data"])

    def speed_mph(self):
        try:
            return self.box.status().get("speed_mph")
        except Exception:
            return None


# ---- local buses (python-can, sim) share CanCore ------------------------------------

def policy_from_cfg(cfg: dict) -> tuple[CanPolicy, list[CanAction], SpeedSignal]:
    pol = CanPolicy(
        tx_enabled=bool(cfg.get("tx_enabled", False)),
        obd_enabled=bool(cfg.get("obd_enabled", True)),
        max_frames_per_sec=int(cfg.get("max_frames_per_sec", 50)),
        raw_allow=[_int(x) for x in cfg.get("raw_tx_allow", [])],
        moving_mph=float(cfg.get("moving_mph", 2)),
    )
    actions = []
    for name, a in (cfg.get("actions") or {}).items():
        actions.append(CanAction(name, a.get("role", "other"), _int(a["id"]), _bytes(a.get("data", "")),
                                 bool(a.get("ext", False)), int(a.get("repeat", 1)), int(a.get("interval_ms", 0))))
    s = cfg.get("speed") or {}
    speed = SpeedSignal(_int(s.get("id", 0)), bool(s.get("ext", False)), int(s.get("start_byte", 0)),
                        int(s.get("n_bytes", 2)), bool(s.get("big_endian", True)), float(s.get("scale", 0.01)),
                        float(s.get("offset", 0)), bool(s.get("kph", True)),
                        _int(s.get("id_mask", 0xFFFFFFFF)), bool(s.get("signed", False)))
    return pol, actions, speed


class LocalCan:
    """CanCore plus a transport. Subclasses provide _write(frame) and a clock."""

    name = "local"

    def __init__(self, policy, actions, speed, clock=None):
        self.lock = threading.RLock()
        self.fake = clock is not None
        self._clock = clock or (lambda: int(time.monotonic() * 1000))
        self.core = CanCore(actions, speed, policy, self._send)
        self.core.begin(self.now())

    def now(self) -> int:
        return self._clock()

    def _send(self, f: CanFrame) -> bool:
        return self._write(f)

    def _write(self, f: CanFrame) -> bool:
        raise NotImplementedError

    def _wait(self, ms: int) -> None:
        time.sleep(ms / 1000)

    @staticmethod
    def _reply(r):
        ok, msg = r
        return {"ok": True, "message": msg} if ok else {"ok": False, "error": msg}

    def receive(self, f: CanFrame) -> None:
        with self.lock:
            self.core.on_frame(f, self.now())

    def tick(self) -> None:
        with self.lock:
            self.core.tick(self.now())

    def status(self):
        with self.lock:
            c, now = self.core, self.now()
            return {"ok": True, "state": "running", "backend": self.name,
                    "mode": "normal" if c.pol.tx_enabled else "listen_only",
                    "obd_enabled": c.pol.tx_enabled and c.pol.obd_enabled,
                    "raw_tx_allow": [f"{i:X}" for i in c.pol.raw_allow],
                    "rx_frames": c.rx_count, "tx_frames": c.tx_count, "last_seq": c.seq,
                    "unique_ids": len(c.ids), "speed_signal": bool(c.sp.id),
                    "speed_mph": round(c.speed_mph, 1) if c.speed_known(now) else None}

    def actions(self):
        return [{"name": a.name, "role": a.role} for a in self.core.actions]

    def frames(self, since=0, limit=200):
        with self.lock:
            fr, nxt = self.core.frames_since(since, limit)
            dropped = max(0, (fr[0].seq if fr else since + 1) - since - 1)
            return {"last_seq": self.core.seq, "next": nxt, "dropped": dropped, "frames": fr}

    def ids(self):
        with self.lock:
            now = self.now()
            return [{"id": f"{s.id:08X}" if s.ext else f"{s.id:03X}", "ext": s.ext, "data": s.data.hex().upper(),
                     "count": s.count, "period_ms": s.period_ms, "age_ms": now - s.last_ms, "changed": s.changed}
                    for s in self.core.ids]

    def clear_ids(self):
        with self.lock:
            self.core.clear_ids()
        return {"ok": True, "message": "ID table cleared"}

    def send(self, id, data, ext=False):
        with self.lock:
            return self._reply(self.core.send_raw(CanFrame(id, bytes(data), ext or id > 0x7FF), self.now()))

    def action(self, name):
        with self.lock:
            return self._reply(self.core.action(name, self.now()))

    def obd(self, request: bytes, tx=0x7DF, ext=False):
        with self.lock:
            ok, msg = self.core.obd_request(tx, ext or tx > 0x7FF, bytes(request), self.now())
        if not ok:
            raise CanError(msg)
        while True:
            with self.lock:
                self.core.tick(self.now())
                state = self.core.iso
            if state not in (ISO_WAIT, ISO_RECV):
                break
            self._wait(2)
        if state != ISO_DONE:
            raise CanError(self.core.iso_err)
        return self.core.iso_ecu, self.core.iso_data()

    def speed_mph(self):
        with self.lock:
            return round(self.core.speed_mph, 1) if self.core.speed_known(self.now()) else None


class PythonCan(LocalCan):
    """A CAN adapter on this computer, through python-can."""

    name = "python-can"

    def __init__(self, cfg: dict):
        try:
            import can
        except ImportError as e:
            raise CanError("the python-can backend needs: pip install python-can") from e
        pol, actions, speed = policy_from_cfg(cfg)
        super().__init__(pol, actions, speed)
        self.can = can
        kw = {"interface": cfg.get("interface", "socketcan"), "channel": cfg.get("channel", "can0")}
        if cfg.get("bitrate"):
            kw["bitrate"] = int(cfg["bitrate"])
        try:
            self.bus = can.Bus(**kw)
        except Exception as e:
            raise CanError(f"can't open CAN interface {kw}: {e}") from e
        threading.Thread(target=self._rx, daemon=True).start()
        threading.Thread(target=self._ticker, daemon=True).start()

    def _write(self, f: CanFrame) -> bool:
        try:
            self.bus.send(self.can.Message(arbitration_id=f.id, data=f.data, is_extended_id=f.ext), timeout=0.05)
            return True
        except Exception:
            return False

    def _rx(self):
        while True:
            m = self.bus.recv(0.1)
            if m is not None and not m.is_remote_frame and not m.is_error_frame:
                self.receive(CanFrame(m.arbitration_id, bytes(m.data), m.is_extended_id))

    def _ticker(self):
        while True:
            time.sleep(0.005)
            self.tick()


def open_can(cfg: dict, box=None):
    backend = str(cfg.get("backend", "none"))
    if backend == "none":
        return NoCan()
    if backend == "box":
        if box is None or not hasattr(box, "_call"):
            raise CanError("can.backend 'box' needs the real ESP32 (box.url), not the simulator; use 'sim'")
        return BoxCan(box)
    if backend == "python-can":
        return PythonCan(cfg)
    if backend == "sim":
        from .simbus import SimCarBus
        return SimCarBus(box=box)
    raise ValueError(f"unknown can.backend {backend!r} (use none, box, python-can or sim)")
