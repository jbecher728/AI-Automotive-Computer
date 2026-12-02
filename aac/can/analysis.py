"""Working with captured traffic: record, summarize, find what changed, decode with a DBC.

The reverse-engineering loop that finds a car's lock frame:
    1. baseline = record(bus, 5)        # leave everything alone
    2. change   = record(bus, 5)        # press the lock button a few times meanwhile
    3. diff(baseline, change)           # IDs/bytes that took values never seen in the baseline
"""

from __future__ import annotations

import time
from collections import defaultdict

from .core import CanFrame

NOISY_VALUES = 6  # a byte with this many distinct values in the baseline is treated as noise


def record(bus, seconds: float, ids: set[int] | None = None, max_frames: int = 20000,
           sleep=time.sleep) -> list[CanFrame]:
    """Collect frames for `seconds` by polling the bus's ring buffer."""
    start = bus.status()["last_seq"]  # only frames from now on
    since, out, waited = start, [], 0.0
    while waited < seconds and len(out) < max_frames:
        step = min(0.1, seconds - waited)
        sleep(step)
        waited += step
        while True:
            r = bus.frames(since=since, limit=200)
            fr = r["frames"]
            out += [f for f in fr if ids is None or f.id in ids]
            since = r["next"]
            if len(fr) < 200:
                break
    return out[:max_frames]


def summarize(frames: list[CanFrame], seconds: float | None = None) -> list[dict]:
    """Per ID: count, rate, distinct payloads, the last payload, and which bytes ever moved."""
    by = defaultdict(list)
    for f in frames:
        by[(f.id, f.ext)].append(f)
    rows = []
    for (fid, ext), fs in sorted(by.items()):
        datas = [f.data for f in fs]
        width = max(len(d) for d in datas)
        moving = [b for b in range(width) if len({d[b] if b < len(d) else None for d in datas}) > 1]
        span = (fs[-1].ms - fs[0].ms) / 1000 if len(fs) > 1 else None
        rows.append({
            "id": fs[0].id_hex(), "count": len(fs),
            "hz": round((len(fs) - 1) / span, 1) if span else None,
            "distinct_payloads": len(set(datas)),
            "last": datas[-1].hex().upper(),
            "changing_bytes": moving,
        })
    return rows


def diff(baseline: list[CanFrame], change: list[CanFrame], include_noisy: bool = False) -> list[dict]:
    """Bytes that, during `change`, held values never seen during `baseline`.
    New IDs (not in the baseline at all) are reported too. Bytes that already took
    many values during the baseline (rolling counters, checksums, sensor noise) are
    left out unless include_noisy, because they'd "change" whatever you do."""
    seen = defaultdict(set)
    for f in baseline:
        for b, v in enumerate(f.data):
            seen[(f.id, f.ext, b)].add(v)
    base_ids = {(f.id, f.ext) for f in baseline}
    hits = defaultdict(lambda: defaultdict(set))
    new_ids = {}
    for f in change:
        key = (f.id, f.ext)
        if key not in base_ids:
            new_ids.setdefault(key, f)
            continue
        for b, v in enumerate(f.data):
            vals = seen[(f.id, f.ext, b)]
            if v not in vals and (include_noisy or len(vals) < NOISY_VALUES):
                hits[key][b].add(v)
    out = []
    for (fid, ext), f in new_ids.items():
        out.append({"id": f.id_hex(), "new_id": True, "example": f.data.hex().upper()})
    for (fid, ext), bytes_ in sorted(hits.items()):
        name = f"{fid:08X}" if ext else f"{fid:03X}"
        out.append({"id": name, "new_id": False,
                    "bytes": {str(b): sorted(f"{v:02X}" for v in vals) for b, vals in sorted(bytes_.items())},
                    "baseline_values": {str(b): sorted(f"{v:02X}" for v in seen[(fid, ext, b)])
                                        for b in sorted(bytes_)}})
    return out


class Dbc:
    """Decode frames with a DBC file (opendbc has DBCs for many cars)."""

    def __init__(self, path: str):
        try:
            import cantools
        except ImportError as e:
            raise RuntimeError("DBC decoding needs: pip install cantools") from e
        self.db = cantools.database.load_file(path, strict=False)
        self.by_id = {m.frame_id: m for m in self.db.messages}

    def decode(self, f: CanFrame) -> dict | None:
        m = self.by_id.get(f.id)
        if m is None:
            return None
        try:
            values = m.decode(f.data.ljust(m.length, b"\0"), decode_choices=True, allow_truncated=True)
        except Exception:
            return None
        return {"message": m.name, "signals": {k: (str(v) if not isinstance(v, (int, float)) else v)
                                               for k, v in values.items()}}

    def latest(self, frames: list[CanFrame], messages: list[str] | None = None) -> dict:
        out = {}
        for f in frames:
            d = self.decode(f)
            if d and (not messages or d["message"] in messages):
                out[d["message"]] = d["signals"]
        return out

    def encode(self, message: str, signals: dict) -> tuple[int, bytes, bool]:
        m = self.db.get_message_by_name(message)
        return m.frame_id, bytes(m.encode(signals, strict=False)), m.is_extended_frame
