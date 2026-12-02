"""Connectors: pluggable integrations, one folder each under connectors/.

A connector is a folder with a connector.yaml manifest and, for CAN-broadcast
ECUs, either a DBC file or a decoder.py. The builder (python -m aac.build) picks
connectors and writes them into aac.yaml and the firmware's build_config.h; at
run time open_engine() turns the selected ones into engine-data sources.

Two kinds:
    can_broadcast  the ECU streams data on CAN (MegaSquirt, Haltech, Holley...);
                   decoded passively, nothing is ever sent to it
    builtin        wraps an adapter that already exists (OBD-II, ELM327, OBD1)

Every source reports the same standard names (STANDARD below), so the AI sees
"rpm", "coolant_f", "afr" whatever ECU is fitted.
"""

from __future__ import annotations

import importlib.util
import os
import time
from dataclasses import dataclass, field
from pathlib import Path

import yaml

from .can.core import CanFrame

CONNECTORS_DIR = Path(os.environ.get("AAC_CONNECTORS", Path(__file__).resolve().parent.parent / "connectors"))

# Standard signal names and units every connector maps onto.
STANDARD = {
    "rpm": "rpm", "speed_mph": "mph", "gear": "", "map_kpa": "kPa", "baro_kpa": "kPa",
    "throttle_pct": "%", "pedal_pct": "%", "engine_load_pct": "%",
    "coolant_f": "°F", "intake_air_f": "°F", "oil_temp_f": "°F", "fuel_temp_f": "°F", "egt_f": "°F",
    "oil_pressure_psi": "psi", "fuel_pressure_psi": "psi",
    "afr": "AFR", "afr_target": "AFR", "afr_left": "AFR", "afr_right": "AFR", "lambda": "λ",
    "ego_correction_pct": "%", "closed_loop_comp_pct": "%", "fuel_trim_pct": "%", "closed_loop": "",
    "timing_deg": "deg", "knock_retard_deg": "deg", "knock_count": "",
    "injector_pw_ms": "ms", "injector_duty_pct": "%", "fuel_flow_lbh": "lb/h",
    "battery_v": "V", "fuel_level_pct": "%", "line_pressure_pct": "%",
    "check_engine": "", "rev_limit_active": "",
}

# name: (ECU unit -> standard unit, standard unit -> ECU unit)
CONVERSIONS = {
    "none": (lambda v: v, lambda v: v),
    "c_to_f": (lambda v: v * 9 / 5 + 32, lambda v: (v - 32) * 5 / 9),
    "k_to_f": (lambda v: (v - 273.15) * 9 / 5 + 32, lambda v: (v - 32) * 5 / 9 + 273.15),
    "kph_to_mph": (lambda v: v * 0.621371, lambda v: v / 0.621371),
    "mps_to_mph": (lambda v: v * 2.236936, lambda v: v / 2.236936),
    "kpa_to_psi": (lambda v: v * 0.1450377, lambda v: v / 0.1450377),
    "lambda_to_afr": (lambda v: v * 14.7, lambda v: v / 14.7),
}


class ConnectorError(Exception):
    pass


def _int(v) -> int:
    return int(v, 0) if isinstance(v, str) else int(v)


@dataclass
class Connector:
    id: str
    path: Path
    manifest: dict

    @property
    def name(self) -> str:
        return self.manifest.get("name", self.id)

    @property
    def kind(self) -> str:
        return self.manifest.get("kind", "can_broadcast")

    @property
    def category(self) -> str:
        return self.manifest.get("category", "ecu")

    @property
    def summary(self) -> str:
        return self.manifest.get("summary", "")

    @property
    def can(self) -> dict:
        return self.manifest.get("can") or {}

    @property
    def uses_can(self) -> bool:
        return bool(self.can)

    @property
    def bitrate(self) -> int | None:
        return int(self.can["bitrate"]) if self.can.get("bitrate") else None

    @property
    def needs_tx(self) -> bool:
        return bool(self.can.get("needs_tx"))

    @property
    def params_spec(self) -> dict:
        return self.manifest.get("params") or {}

    def params(self, given: dict | None = None) -> dict:
        given = dict(given or {})
        unknown = set(given) - set(self.params_spec)
        if unknown:
            raise ConnectorError(f"{self.id} has no setting {', '.join(sorted(unknown))}; "
                                 f"it takes: {', '.join(self.params_spec) or 'nothing'}")
        out = {k: spec.get("default") for k, spec in self.params_spec.items()}
        out.update(given)
        return out

    def setup_text(self) -> str:
        p = self.path / "SETUP.md"
        return p.read_text() if p.exists() else f"## {self.name}\n\nNo setup notes.\n"

    def decoder(self, params: dict | None = None):
        if self.kind != "can_broadcast":
            raise ConnectorError(f"{self.id} is not a CAN broadcast connector")
        params = self.params(params)
        if self.can.get("decoder"):
            mod_path = self.path / self.can["decoder"]
            spec = importlib.util.spec_from_file_location(f"aac_connector_{self.id.replace('-', '_')}", mod_path)
            mod = importlib.util.module_from_spec(spec)
            spec.loader.exec_module(mod)
            return mod.Decoder(params)
        return DbcDecoder(self, params)

    def sim_values(self) -> dict:
        return dict(self.manifest.get("sim") or {})


class DbcDecoder:
    """Decodes a connector's DBC and maps signals to standard names."""

    def __init__(self, connector: Connector, params: dict):
        import cantools
        self.connector = connector
        self.dbc_path = (connector.path / connector.can["dbc"]).resolve()
        self.db = cantools.database.load_file(str(self.dbc_path), strict=False)
        default_base = connector.can.get("default_base_id")
        base = params.get("base_id")
        self.offset = (_int(base) - _int(default_base)) if default_base is not None and base is not None else 0
        self.by_id = {m.frame_id: m for m in self.db.messages}
        self.mapping = {}  # standard name -> (message, signal, convert)
        for std, spec in (connector.manifest.get("signals") or {}).items():
            spec = {"signal": spec} if isinstance(spec, str) else spec
            msg_name, sig_name = spec["signal"].split(".", 1)
            msg = self.db.get_message_by_name(msg_name)
            msg.get_signal_by_name(sig_name)  # raises if the manifest names a missing signal
            conv = spec.get("convert", "none")
            if conv not in CONVERSIONS:
                raise ConnectorError(f"{connector.id}: unknown conversion {conv!r}")
            self.mapping[std] = (msg, sig_name, conv)

    def _msg(self, frame):
        return self.by_id.get(frame.id - self.offset)

    def decode_raw(self, frame) -> dict | None:
        m = self._msg(frame)
        if m is None or m.is_extended_frame != frame.ext:
            return None
        try:
            return m.decode(bytes(frame.data).ljust(m.length, b"\0"), decode_choices=False, allow_truncated=True)
        except Exception:
            return None

    def decode(self, frame) -> dict | None:
        raw = self.decode_raw(frame)
        if raw is None:
            return None
        m = self._msg(frame)
        out = {}
        for std, (msg, sig, conv) in self.mapping.items():
            if msg is m and sig in raw:
                out[std] = round(CONVERSIONS[conv][0](raw[sig]), 3)
        return out

    def encode(self, values: dict) -> list:
        frames = []
        for m in self.db.messages:
            sigs = {}
            for s in m.signals:
                v = 0
                for std, (msg, sig, conv) in self.mapping.items():
                    if msg is m and sig == s.name and std in values:
                        v = CONVERSIONS[conv][1](float(values[std]))
                lo = s.minimum if s.minimum is not None else None
                if lo is not None and v < lo:
                    v = lo
                sigs[s.name] = v
            try:
                data = m.encode(sigs, strict=False, scaling=True, padding=False)
            except Exception:
                continue
            frames.append(CanFrame(m.frame_id + self.offset, bytes(data), m.is_extended_frame))
        return frames

    def speed_signal(self) -> dict | None:
        std = self.connector.manifest.get("speed")
        if not std or std not in self.mapping:
            return None
        msg, sig_name, conv = self.mapping[std]
        s = msg.get_signal_by_name(sig_name)
        if s.length not in (8, 16, 32):
            raise ConnectorError(f"{self.connector.id}: speed signal must be 8, 16 or 32 bits for the firmware")
        big = s.byte_order == "big_endian"
        start_byte = s.start // 8 if big else s.start // 8
        if (not big and s.start % 8) or (big and s.start % 8 != 7):
            raise ConnectorError(f"{self.connector.id}: speed signal isn't byte-aligned")
        scale, kph = float(s.scale), True
        if conv == "kph_to_mph":
            kph = True
        elif conv == "mps_to_mph":
            scale, kph = scale * 3.6, True
        elif conv == "none":
            kph = False  # already mph
        else:
            raise ConnectorError(f"{self.connector.id}: can't express speed conversion {conv} in firmware")
        return {"id": msg.frame_id + self.offset, "ext": bool(msg.is_extended_frame), "start_byte": start_byte,
                "n_bytes": s.length // 8, "big_endian": big, "scale": scale, "offset": float(s.offset),
                "kph": kph, "id_mask": 0xFFFFFFFF, "signed": bool(s.is_signed)}


def load_catalog(path: Path | None = None) -> dict[str, Connector]:
    root = Path(path or CONNECTORS_DIR)
    out = {}
    for d in sorted(root.iterdir()) if root.exists() else []:
        mf = d / "connector.yaml"
        if mf.exists():
            with mf.open() as f:
                man = yaml.safe_load(f) or {}
            out[man.get("id", d.name)] = Connector(man.get("id", d.name), d, man)
    return out


def parse_choice(text: str) -> tuple[str, dict]:
    """'holley:serial=123456,foo=bar' -> ('holley', {'serial': '123456', 'foo': 'bar'})"""
    cid, _, rest = text.partition(":")
    params = {}
    for part in filter(None, rest.split(",")):
        k, eq, v = part.partition("=")
        if not eq:
            raise ConnectorError(f"setting {part!r} needs a value, like {part}=...")
        params[k.strip()] = v.strip()
    return cid.strip(), params


# ---- run time ----------------------------------------------------------------------------

@dataclass
class ConnectorEngine:
    """Engine data from one CAN-broadcast connector, read passively off the bus."""

    connector: Connector
    decoder: object
    can: object
    window_s: float = 0.4
    latest: dict = field(default_factory=dict)

    @property
    def name(self) -> str:
        return f"connector:{self.connector.id}"

    def _sleep(self):
        if getattr(self.can, "fake", False) and hasattr(self.can, "advance"):
            return lambda s: self.can.advance(int(s * 1000))
        return time.sleep

    def _sample(self) -> dict:
        from .can import CanError
        from .can.analysis import record
        try:
            frames = record(self.can, self.window_s, sleep=self._sleep())
        except CanError as e:
            from .engine import EngineError
            raise EngineError(str(e)) from e
        got = {}
        for f in frames:
            d = self.decoder.decode(f)
            if d:
                got.update(d)
        if not got:
            from .engine import EngineError
            raise EngineError(f"no {self.connector.name} data on the CAN bus. Is the ECU on, broadcasting, "
                              f"and is the bus at {self.connector.bitrate} bit/s? See connectors/"
                              f"{self.connector.id}/SETUP.md")
        self.latest = got
        return got

    def read(self, names=None):
        vals = self._sample()
        return [{"name": k, "value": v, "unit": STANDARD.get(k, "")}
                for k, v in vals.items() if not names or k in names]

    def summary(self):
        try:
            vals = self._sample()
        except Exception:
            return {"rpm": None, "speed_mph": None}
        return {"rpm": vals.get("rpm"), "speed_mph": vals.get("speed_mph")}

    def codes(self):
        from .engine import EngineError
        raise EngineError(f"{self.connector.name} doesn't send trouble codes on its broadcast; "
                          "check its tuning software")


class MultiEngine:
    """Several engine-data sources at once. For each value, the first source that has it wins."""

    name = "connectors"

    def __init__(self, sources: list):
        self.sources = sources

    def read(self, names=None):
        from .engine import EngineError
        out, seen, errors = [], set(), []
        for s in self.sources:
            try:
                rows = s.read(names)
            except EngineError as e:
                errors.append(f"{s.name}: {e}")
                continue
            for r in rows:
                if r["name"] not in seen:
                    seen.add(r["name"])
                    out.append({**r, "source": s.name})
        if not out and errors:
            raise EngineError("; ".join(errors))
        return out

    def summary(self):
        out = {"rpm": None, "speed_mph": None}
        for s in self.sources:
            try:
                sm = s.summary()
            except Exception:
                continue
            for k in out:
                if out[k] is None and sm.get(k) is not None:
                    out[k] = sm[k]
        return out

    def codes(self):
        from .engine import EngineError
        out, errors = [], []
        for s in self.sources:
            try:
                out += [{**c, "source": s.name} for c in s.codes()]
            except EngineError as e:
                errors.append(f"{s.name}: {e}")
        if not out and errors and len(errors) == len(self.sources):
            raise EngineError("; ".join(errors))
        return out

    def clear_codes(self):
        from .engine import EngineError
        done = [f"{s.name}: {s.clear_codes()}" for s in self.sources if hasattr(s, "clear_codes")]
        if not done:
            raise EngineError("none of the configured sources can clear codes")
        return "; ".join(done)

    def vin(self):
        for s in self.sources:
            if hasattr(s, "vin"):
                return s.vin()
        from .engine import EngineError
        raise EngineError("no source here reports a VIN")


def open_sources(sources_cfg: list, box=None, can=None, catalog: dict | None = None):
    """aac.yaml engine.sources -> MultiEngine."""
    from . import engine as eng
    catalog = catalog or load_catalog()
    built = []
    for item in sources_cfg or []:
        cid = item["connector"] if isinstance(item, dict) else str(item)
        params = (item.get("params") if isinstance(item, dict) else None) or {}
        if cid not in catalog:
            raise ConnectorError(f"unknown connector {cid!r}; see python -m aac.build --list")
        c = catalog[cid]
        if c.kind == "builtin":
            adapter = c.manifest["adapter"]
            built.append(eng.open_engine({"adapter": adapter, **c.params(params)}, box, can))
        else:
            if can is None or getattr(can, "name", "none") == "none":
                raise ConnectorError(f"{c.name} needs a CAN bus: set can.backend in aac.yaml")
            dec = c.decoder(params)
            if getattr(can, "name", "") == "sim" and hasattr(can, "emulate"):
                can.emulate(dec, c.sim_values())
            built.append(ConnectorEngine(c, dec, can))
    if not built:
        raise ConnectorError("engine.adapter is 'connectors' but engine.sources is empty; run python -m aac.build")
    return MultiEngine(built)
