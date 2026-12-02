"""Engine-data adapters: what the car's own computer says.

Every adapter answers the same three calls:
    read(names=None) -> list of {"name", "value", "unit"}
    summary()        -> {"rpm": float|None, "speed_mph": float|None}  (for the safety guard)
    codes()          -> list of {"code", "description"}
and optionally clear_codes().

    none    no engine data (relay box only)
    demo    made-up numbers that follow the simulator's engine
    obd2    any 1996+ car through an ELM327 adapter (USB, Bluetooth, Wi-Fi)
    can_obd2 any 2008+ car (and many 2003+) straight over the CAN bus: no ELM327,
            uses whichever CAN backend aac.yaml sets (the ESP32 box, a python-can
            adapter, or the simulator)
    xj_sbec 1991-95 Chrysler/Jeep SBEC (OBD1) through the xj-scanner Arduino Nano bridge
    connectors  one or more connectors from connectors/ (MegaSquirt, Holley, Haltech...),
            chosen with the builder: python -m aac.build
"""

from __future__ import annotations

import random
import threading


class EngineError(Exception):
    pass


class NoEngine:
    name = "none"

    def read(self, names=None):
        raise EngineError("no engine-data adapter configured (engine.adapter is 'none' in aac.yaml)")

    def summary(self):
        return {"rpm": None, "speed_mph": None}

    def codes(self):
        raise EngineError("no engine-data adapter configured")


class DemoEngine:
    """Plausible numbers. Idles when the simulated engine runs, zeros when it doesn't."""

    name = "demo"

    def __init__(self, box=None):
        self.box = box

    def _running(self):
        try:
            return bool(self.box.status().get("engine_running")) if self.box else True
        except Exception:
            return False

    def read(self, names=None):
        run = self._running()
        rows = [
            ("rpm", round(random.uniform(680, 760)) if run else 0, "rpm"),
            ("speed_mph", 0, "mph"),
            ("coolant_f", 188 if run else 72, "°F"),
            ("intake_air_f", 95 if run else 70, "°F"),
            ("throttle_pct", round(random.uniform(0, 1.5), 1) if run else 0, "%"),
            ("engine_load_pct", round(random.uniform(18, 24), 1) if run else 0, "%"),
            ("battery_v", 14.1 if run else 12.5, "V"),
            ("fuel_level_pct", 62, "%"),
        ]
        out = [{"name": n, "value": v, "unit": u} for n, v, u in rows]
        return [r for r in out if not names or r["name"] in names]

    def summary(self):
        vals = {r["name"]: r["value"] for r in self.read()}
        return {"rpm": vals["rpm"], "speed_mph": vals["speed_mph"]}

    def codes(self):
        return [{"code": "P0442", "description": "Evaporative emission system leak detected (small leak) [demo]"}]

    def clear_codes(self):
        return "demo: codes cleared"


class Obd2Engine:
    """Standard OBD-II through an ELM327, using the python-obd library."""

    name = "obd2"
    PIDS = [  # (our name, python-obd command, unit, converter)
        ("rpm", "RPM", "rpm", lambda q: round(q.magnitude)),
        ("speed_mph", "SPEED", "mph", lambda q: round(q.to("mph").magnitude, 1)),
        ("coolant_f", "COOLANT_TEMP", "°F", lambda q: round(q.to("degF").magnitude)),
        ("intake_air_f", "INTAKE_TEMP", "°F", lambda q: round(q.to("degF").magnitude)),
        ("throttle_pct", "THROTTLE_POS", "%", lambda q: round(q.magnitude, 1)),
        ("engine_load_pct", "ENGINE_LOAD", "%", lambda q: round(q.magnitude, 1)),
        ("battery_v", "CONTROL_MODULE_VOLTAGE", "V", lambda q: round(q.magnitude, 2)),
        ("fuel_level_pct", "FUEL_LEVEL", "%", lambda q: round(q.magnitude, 1)),
        ("short_fuel_trim_pct", "SHORT_FUEL_TRIM_1", "%", lambda q: round(q.magnitude, 1)),
        ("long_fuel_trim_pct", "LONG_FUEL_TRIM_1", "%", lambda q: round(q.magnitude, 1)),
        ("maf_gps", "MAF", "g/s", lambda q: round(q.magnitude, 2)),
        ("timing_advance_deg", "TIMING_ADVANCE", "deg", lambda q: round(q.magnitude, 1)),
    ]

    def __init__(self, port="auto"):
        try:
            import obd
        except ImportError as e:
            raise EngineError("the obd2 adapter needs python-obd: pip install obd") from e
        self.obd = obd
        self.port = None if port in (None, "auto") else port
        self.conn = None
        self.lock = threading.Lock()

    def _conn(self):
        if self.conn is None or not self.conn.is_connected():
            self.conn = self.obd.OBD(self.port, fast=False, timeout=2)
            if not self.conn.is_connected():
                self.conn = None
                raise EngineError("no answer from the OBD-II adapter. Key on? Adapter plugged in and paired?")
        return self.conn

    def read(self, names=None):
        out = []
        with self.lock:
            conn = self._conn()
            for name, cmd, unit, conv in self.PIDS:
                if names and name not in names:
                    continue
                command = getattr(self.obd.commands, cmd)
                if not conn.supports(command):
                    continue
                r = conn.query(command)
                if not r.is_null():
                    out.append({"name": name, "value": conv(r.value), "unit": unit})
        return out

    def summary(self):
        try:
            vals = {r["name"]: r["value"] for r in self.read(["rpm", "speed_mph"])}
        except EngineError:
            return {"rpm": None, "speed_mph": None}
        return {"rpm": vals.get("rpm"), "speed_mph": vals.get("speed_mph")}

    def codes(self):
        with self.lock:
            r = self._conn().query(self.obd.commands.GET_DTC)
        return [{"code": c, "description": d or "unknown"} for c, d in (r.value or [])]

    def clear_codes(self):
        with self.lock:
            self._conn().query(self.obd.commands.CLEAR_DTC)
        return "fault codes cleared (this also resets the readiness monitors)"


class XjSbecEngine:
    """1991-95 Chrysler/Jeep SBEC through the xj-scanner Nano bridge."""

    name = "xj_sbec"
    NAMES = {0x11: "rpm", 0x41: "speed_mph", 0x05: "coolant_f", 0x1B: "intake_air_f",
             0x07: "throttle_v", 0x0B: "map_psi", 0x02: "o2_upstream_v", 0x0A: "battery_v",
             0x15: "spark_advance_deg", 0x0C: "iac_steps", 0x0E: "long_term_fuel_trim_counts"}

    def __init__(self, port="auto"):
        from .xj import xj_protocol as xp
        self.xp = xp
        self.port = port or "auto"
        self.link = None
        self.lock = threading.Lock()

    def _link(self):
        if self.link is None:
            try:
                self.link = self.xp.Link.open(self.port, inverted=True, on_info=lambda s: None)
                swap, _ = self.link.detect_byte_order()
                if swap is None:
                    raise EngineError("bridge found, but the engine computer isn't answering. Key on?")
            except self.xp.LinkError as e:
                self.link = None
                raise EngineError(str(e)) from e
        return self.link

    def read(self, names=None):
        out = []
        with self.lock:
            link = self._link()
            for pid, name in self.NAMES.items():
                if names and name not in names:
                    continue
                p = self.xp.PARAMS_BY_PID[pid]
                try:
                    out.append({"name": name, "value": link.read_param(pid), "unit": p.unit})
                except self.xp.LinkError:
                    continue
        return out

    def summary(self):
        try:
            vals = {r["name"]: r["value"] for r in self.read(["rpm", "speed_mph"])}
        except EngineError:
            return {"rpm": None, "speed_mph": None}
        return {"rpm": vals.get("rpm"), "speed_mph": vals.get("speed_mph")}

    def codes(self):
        with self.lock:
            codes, ok, _ = self._link().read_codes()
        return [{"code": f"{c:02X}", "description": self.xp.describe_code(c)} for c in codes]

    def clear_codes(self):
        with self.lock:
            self._link().erase_codes()
        return "fault codes erased (this also clears what the computer learned about fuel)"


class CanObdEngine:
    """OBD-II (SAE J1979) straight over the CAN bus."""

    name = "can_obd2"

    def __init__(self, can, tx=0x7DF):
        self.can = can
        self.tx = tx
        self.supported = None

    def _ask(self, request: bytes):
        from ..can import CanError
        try:
            return self.can.obd(request, self.tx)[1]
        except CanError as e:
            raise EngineError(str(e)) from e

    def _supported(self):
        if self.supported is None:
            from ..can import obd
            sup = []
            for base in (0x00, 0x20, 0x40):
                if base and base not in sup:
                    break
                try:
                    sup += obd.decode_supported(base, obd.check_answer(0x01, self._ask(bytes([0x01, base])), base))
                except (EngineError, obd.ObdError):
                    if not base:
                        raise
                    break
            self.supported = set(sup)
        return self.supported

    def read(self, names=None):
        from ..can import obd
        sup = self._supported()
        out = []
        for pid, (name, unit, _) in obd.PIDS.items():
            if pid not in sup or (names and name not in names):
                continue
            try:
                row = obd.decode_pid(pid, obd.check_answer(0x01, self._ask(bytes([0x01, pid])), pid))
            except (EngineError, obd.ObdError):
                continue
            out.append(row)
        return out

    def summary(self):
        mph = self.can.speed_mph()
        try:
            vals = {r["name"]: r["value"] for r in self.read(["rpm", "speed_mph"])}
        except EngineError:
            vals = {}
        return {"rpm": vals.get("rpm"), "speed_mph": mph if mph is not None else vals.get("speed_mph")}

    def codes(self):
        from ..can import obd
        out = []
        for svc, kind in ((0x03, "stored"), (0x07, "pending")):
            try:
                codes = obd.decode_dtcs(svc, self._ask(bytes([svc])))
            except (EngineError, obd.ObdError):
                if svc == 0x03:
                    raise
                continue
            out += [{"code": c, "status": kind, "description": obd.DTC_HINTS.get(c, "see the car's service info")}
                    for c in codes]
        return out

    def clear_codes(self):
        from ..can import obd
        obd.check_answer(0x04, self._ask(bytes([0x04])))
        return "fault codes cleared (this also resets the readiness monitors)"

    def vin(self):
        from ..can import obd
        return obd.decode_vin(self._ask(bytes([0x09, 0x02])))


def open_engine(cfg: dict, box=None, can=None):
    kind = str(cfg.get("adapter", "none"))
    if kind == "none":
        return NoEngine()
    if kind == "demo":
        return DemoEngine(box)
    if kind == "obd2":
        return Obd2Engine(cfg.get("port", "auto"))
    if kind == "connectors":
        from ..connectors import open_sources
        return open_sources(cfg.get("sources") or [], box, can)
    if kind == "can_obd2":
        if can is None or getattr(can, "name", "none") == "none":
            raise ValueError("engine.adapter can_obd2 needs a CAN bus: set can.backend in aac.yaml")
        return CanObdEngine(can, int(str(cfg.get("tx", "7DF")), 16))
    if kind == "xj_sbec":
        return XjSbecEngine(cfg.get("port", "auto"))
    raise ValueError(f"unknown engine adapter {kind!r} (use none, demo, obd2 or xj_sbec)")
