"""The builder: pick connectors, and it wires them into the project.

    python -m aac.build                         # step-by-step wizard
    python -m aac.build --list                  # what's available
    python -m aac.build --add megasquirt --can box
    python -m aac.build --add holley:serial=123456 --add obd2-elm327 --can python-can --channel can0
    python -m aac.build --add rusefi --can sim  # try it on the simulator
    python -m aac.build --check                 # self-test every connector
    python -m aac.build --show                  # what the last build chose

What it does:
  1. checks the choices fit together (one CAN bus runs at one speed, settings are valid)
  2. self-tests each connector (encode -> decode round trip, dependencies present)
  3. writes aac.yaml (engine + can sections; the rest of your file is kept, old copy saved as .bak)
  4. writes firmware/aac_esp32/build_config.h (CAN bitrate, transmit mode, speed signal for
     the box's own moving guard), only needed when the ESP32 box is the CAN interface
  5. writes build/SETUP.md (setup steps for everything you picked) and build/build.json
"""

from __future__ import annotations

import argparse
import difflib
import json
import shutil
import sys
from datetime import datetime, timezone
from pathlib import Path

import yaml

from .connectors import STANDARD, Connector, ConnectorError, load_catalog, parse_choice

ROOT = Path(__file__).resolve().parent.parent
CAN_BACKENDS = {
    "box": "the ESP32 relay box's CAN port (SN65HVD230 transceiver on GPIO 4/13)",
    "python-can": "a CAN adapter on this computer (Pi CAN HAT, CANable, PCAN...)",
    "sim": "the simulator: no hardware, try everything now",
}


class BuildError(Exception):
    pass


# ---- planning -----------------------------------------------------------------------------

def plan(choices: list[tuple[str, dict]], can_backend: str | None, catalog: dict[str, Connector],
         interface: str = "socketcan", channel: str = "can0") -> dict:
    if not choices:
        raise BuildError("pick at least one connector (python -m aac.build --list)")
    seen, picked = set(), []
    for cid, params in choices:
        if cid not in catalog:
            close = difflib.get_close_matches(cid.lower(), list(catalog), n=3, cutoff=0.6)
            raise BuildError(f"no connector called {cid!r}" + (f"; did you mean {', '.join(close)}?" if close else "")
                             + " (python -m aac.build --list)")
        if cid in seen:
            raise BuildError(f"{cid} is picked twice")
        seen.add(cid)
        c = catalog[cid]
        try:
            picked.append((c, c.params(params)))
        except ConnectorError as e:
            raise BuildError(str(e)) from e

    can_users = [c for c, _ in picked if c.uses_can]
    rates = {c.bitrate for c in can_users if c.bitrate}
    if len(rates) > 1:
        detail = ", ".join(f"{c.id} at {c.bitrate // 1000} kbit/s" for c in can_users)
        raise BuildError(f"these can't share one CAN bus: {detail}. A bus runs at one speed. Pick one of them, "
                         "or use the ESP32 for one bus and a python-can adapter for the other (two builds).")
    if can_users and not can_backend:
        raise BuildError(f"{', '.join(c.id for c in can_users)} need(s) a CAN bus: add --can box, "
                         "--can python-can or --can sim")
    if can_backend and can_backend not in CAN_BACKENDS:
        raise BuildError(f"--can must be one of {', '.join(CAN_BACKENDS)}")
    return {
        "connectors": [{"connector": c.id, "params": p} for c, p in picked],
        "picked": picked,
        "can_backend": can_backend if can_users else None,
        "bitrate": rates.pop() if rates else None,
        "needs_tx": any(c.needs_tx for c in can_users),
        "interface": interface, "channel": channel,
    }


# ---- self-tests ---------------------------------------------------------------------------

def self_test(c: Connector, params: dict | None = None) -> list[str]:
    """Problems found (empty list = passed)."""
    problems = []
    if c.kind == "builtin":
        need = {"obd2": "obd", "xj_sbec": "serial", "can_obd2": None}.get(c.manifest.get("adapter"))
        if need:
            try:
                __import__(need)
            except ImportError:
                problems.append(f"needs the Python package {'python-obd' if need == 'obd' else 'pyserial'}: "
                                "pip install -r requirements.txt")
        return problems
    try:
        dec = c.decoder(params or {})
    except Exception as e:  # a broken DBC, manifest or decoder
        return [f"can't load: {e}"]
    values = c.sim_values()
    if not values:
        return ["manifest has no sim: values to test with"]
    got = {}
    for f in dec.encode(values):
        d = dec.decode(f)
        if d:
            got.update(d)
    for k, v in values.items():
        if k not in got:
            problems.append(f"{k} didn't come back from encode/decode")
        elif abs(got[k] - v) > max(0.15, abs(v) * 0.01):
            problems.append(f"{k}: sent {v}, decoded {got[k]}")
    unknown = [k for k in got if k not in STANDARD]
    if unknown:
        problems.append(f"non-standard names {unknown}; add them to STANDARD in aac/connectors.py")
    if c.manifest.get("speed"):
        try:
            dec.speed_signal()
        except Exception as e:
            problems.append(f"speed signal: {e}")
    return problems


# ---- writing ------------------------------------------------------------------------------

def speed_for(p: dict) -> dict | None:
    for c, params in p["picked"]:
        if c.kind == "can_broadcast" and c.manifest.get("speed"):
            return c.decoder(params).speed_signal()
    return None


def _cfloat(x: float) -> str:
    """A C++ float literal: 0.0f, 0.36f, 1e-05f (never "0f", which doesn't compile)."""
    t = "%.9g" % x
    if "." not in t and "e" not in t:
        t += ".0"
    return t + "f"


def firmware_header(p: dict) -> str:
    lines = [
        "// Generated by python -m aac.build. Don't edit: run the builder again instead.",
        f"// Connectors: {', '.join(c.id for c, _ in p['picked'])}",
        f"// Built: {datetime.now(timezone.utc).isoformat(timespec='seconds')}",
        "#pragma once",
        "",
    ]
    if p["can_backend"] == "box":
        lines += [
            "#define CAN_ENABLED true",
            f"#define CAN_BITRATE {p['bitrate']}",
            f"#define CAN_TX_ENABLED {'true' if p['needs_tx'] else 'false'}"
            + ("   // OBD-II requests only; raw frames stay off until you allow-list IDs" if p["needs_tx"]
               else "   // listen-only: ECU broadcasts are read, nothing is sent"),
        ]
        sp = speed_for(p)
        if sp:
            lines += [
                "",
                "// Vehicle speed from the ECU's broadcast, for the box's own moving guard.",
                "#define AAC_BUILD_SPEED {0x%X, %s, %d, %d, %s, %s, %s, %s, 0x%XUL, %s}" % (
                    sp["id"], str(sp["ext"]).lower(), sp["start_byte"], sp["n_bytes"],
                    str(sp["big_endian"]).lower(), _cfloat(sp["scale"]), _cfloat(sp["offset"]), str(sp["kph"]).lower(),
                    sp["id_mask"], str(sp["signed"]).lower()),
            ]
    else:
        lines += ["// The ESP32 isn't the CAN interface in this build.", "#define CAN_ENABLED false"]
    return "\n".join(lines) + "\n"


def updated_config(existing: dict, p: dict) -> dict:
    cfg = dict(existing or {})
    cfg["engine"] = {"adapter": "connectors", "sources": p["connectors"]}
    can = dict(cfg.get("can") or {})
    if p["can_backend"]:
        can["backend"] = p["can_backend"]
        can["bitrate"] = p["bitrate"]
        dbcs = [c for c, _ in p["picked"] if c.can.get("dbc")]
        if dbcs:
            can["dbc"] = str((dbcs[0].path / dbcs[0].can["dbc"]).resolve().relative_to(ROOT))
        if p["can_backend"] == "python-can":
            can["interface"], can["channel"] = p["interface"], p["channel"]
            can["tx_enabled"] = bool(p["needs_tx"])
            sp = speed_for(p)
            if sp:
                can["speed"] = sp
    else:
        can["backend"] = can.get("backend", "none") if can.get("backend") not in (None, "sim") else "none"
    cfg["can"] = can
    if p["can_backend"] == "sim":
        cfg.setdefault("box", {})["url"] = "sim"
    return cfg


def setup_guide(p: dict) -> str:
    out = ["# Your build", "",
           f"Connectors: **{', '.join(c.name for c, _ in p['picked'])}**", ""]
    if p["can_backend"]:
        out += [f"CAN: **{CAN_BACKENDS[p['can_backend']]}** at **{p['bitrate'] // 1000} kbit/s**"
                + (", OBD-II requests on" if p["needs_tx"] else ", listen-only"), ""]
    out += ["## Next steps", ""]
    n = 1
    if p["can_backend"] == "box":
        out += [f"{n}. Flash the ESP32 again: the builder wrote `firmware/aac_esp32/build_config.h` "
                "(bitrate, transmit mode, speed signal). Open `aac_esp32.ino` in the Arduino IDE and upload.", ""]
        n += 1
    if p["can_backend"] == "python-can":
        out += [f"{n}. Bring the CAN interface up, e.g. `sudo ip link set {p['channel']} up type can bitrate "
                f"{p['bitrate']}`" + (" listen-only on" if not p["needs_tx"] else "") + ".", ""]
        n += 1
    out += [f"{n}. Do the steps for each connector below.", "",
            f"{n + 1}. With the key on: `python -m aac.cli engine`. You should see live values.", "",
            f"{n + 2}. Start the MCP server and ask your AI what the engine is doing.", ""]
    for c, _ in p["picked"]:
        out += [c.setup_text().strip(), ""]
    return "\n".join(out)


def write(p: dict, config_path: Path, out_dir: Path, fw_dir: Path, dry_run: bool = False) -> list[str]:
    written = []
    existing = {}
    if config_path.exists():
        existing = yaml.safe_load(config_path.read_text()) or {}
    elif (ROOT / "aac.example.yaml").exists():
        existing = yaml.safe_load((ROOT / "aac.example.yaml").read_text()) or {}
    cfg = updated_config(existing, p)
    header = firmware_header(p)
    guide = setup_guide(p)
    record = {"built": datetime.now(timezone.utc).isoformat(timespec="seconds"),
              "connectors": p["connectors"], "can_backend": p["can_backend"], "bitrate": p["bitrate"]}
    if dry_run:
        return ["(dry run: nothing written)"]
    if config_path.exists():
        shutil.copy(config_path, config_path.with_name(config_path.name + ".bak"))
    config_path.write_text("# aac.yaml. The engine and can sections were written by python -m aac.build.\n"
                           + yaml.safe_dump(cfg, sort_keys=False))
    written.append(str(config_path))
    fw_dir.mkdir(parents=True, exist_ok=True)
    (fw_dir / "build_config.h").write_text(header)
    written.append(str(fw_dir / "build_config.h"))
    out_dir.mkdir(parents=True, exist_ok=True)
    (out_dir / "SETUP.md").write_text(guide)
    (out_dir / "build.json").write_text(json.dumps(record, indent=2))
    written += [str(out_dir / "SETUP.md"), str(out_dir / "build.json")]
    return written


# ---- the wizard ---------------------------------------------------------------------------

def _ask(prompt: str, default: str = "") -> str:
    shown = f" [{default}]" if default else ""
    try:
        got = input(f"{prompt}{shown}: ").strip()
    except EOFError:
        got = ""
    return got or default


def wizard(catalog: dict[str, Connector]) -> tuple[list[tuple[str, dict]], str | None, str, str]:
    ids = list(catalog)
    print("\nAI Automotive Computer: connector builder\n")
    print("Engine computers and data sources you can add:\n")
    for i, cid in enumerate(ids, 1):
        c = catalog[cid]
        bus = f"CAN {c.bitrate // 1000}k" if c.bitrate else "USB/serial"
        print(f"  {i:2}. {c.name}  ({bus})")
        print(f"      {c.summary}")
    raw = _ask("\nWhich ones? Numbers or names, comma-separated (e.g. 1 or megasquirt)")
    choices = []
    for tok in filter(None, (t.strip() for t in raw.split(","))):
        cid = ids[int(tok) - 1] if tok.isdigit() and 0 < int(tok) <= len(ids) else tok
        if cid not in catalog:
            raise BuildError(f"{tok!r} isn't on the list")
        params = {}
        for k, spec in catalog[cid].params_spec.items():
            print(f"\n  {catalog[cid].name}: {k}. {spec.get('help', '')}")
            params[k] = _ask(f"  {k}", str(spec.get("default", "")))
        choices.append((cid, params))
    backend, interface, channel = None, "socketcan", "can0"
    if any(catalog[c].uses_can for c, _ in choices):
        print("\nHow will this computer reach the CAN bus?")
        keys = list(CAN_BACKENDS)
        for i, k in enumerate(keys, 1):
            print(f"  {i}. {k}: {CAN_BACKENDS[k]}")
        b = _ask("Pick one", "1")
        backend = keys[int(b) - 1] if b.isdigit() and 0 < int(b) <= len(keys) else b
        if backend == "python-can":
            interface = _ask("python-can interface (socketcan, slcan, pcan, kvaser, gs_usb...)", "socketcan")
            channel = _ask("channel (can0, /dev/ttyACM0...)", "can0")
    return choices, backend, interface, channel


# ---- main -----------------------------------------------------------------------------------

def list_text(catalog: dict[str, Connector]) -> str:
    rows = []
    for cid, c in catalog.items():
        bus = f"CAN {c.bitrate // 1000}k" if c.bitrate else "serial/USB"
        params = ", ".join(f"{k}=" for k in c.params_spec)
        rows.append(f"  {cid:14} {bus:11} {c.name}" + (f"\n  {'':14} {'':11} settings: {params}" if params else ""))
    return "Connectors (python -m aac.build --add <id>[:setting=value,...]):\n\n" + "\n".join(rows)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="Pick connectors and wire them into AI Automotive Computer")
    ap.add_argument("--list", action="store_true", help="list available connectors")
    ap.add_argument("--add", action="append", default=[], metavar="ID[:k=v,...]", help="add a connector")
    ap.add_argument("--can", choices=list(CAN_BACKENDS), help="how to reach the CAN bus")
    ap.add_argument("--interface", default="socketcan", help="python-can interface (with --can python-can)")
    ap.add_argument("--channel", default="can0", help="python-can channel (with --can python-can)")
    ap.add_argument("--check", action="store_true", help="self-test every connector and exit")
    ap.add_argument("--show", action="store_true", help="show what the last build picked")
    ap.add_argument("--config", default=str(ROOT / "aac.yaml"), help="aac.yaml to update")
    ap.add_argument("--out", default=str(ROOT / "build"), help="where SETUP.md and build.json go")
    ap.add_argument("--firmware-dir", default=str(ROOT / "firmware" / "aac_esp32"))
    ap.add_argument("--dry-run", action="store_true", help="check everything, write nothing")
    ap.add_argument("--yes", "-y", action="store_true", help="don't ask for confirmation")
    a = ap.parse_args(argv)
    catalog = load_catalog()

    if a.list:
        print(list_text(catalog))
        return 0
    if a.show:
        f = Path(a.out) / "build.json"
        print(f.read_text() if f.exists() else "Nothing built yet.")
        return 0
    if a.check:
        bad = 0
        for cid, c in catalog.items():
            probs = self_test(c)
            print(f"  {'ok  ' if not probs else 'FAIL'} {cid}" + ("" if not probs else ": " + "; ".join(probs)))
            bad += bool(probs)
        return 1 if bad else 0

    try:
        if a.add:
            choices = [parse_choice(x) for x in a.add]
            backend, interface, channel = a.can, a.interface, a.channel
        else:
            choices, backend, interface, channel = wizard(catalog)
        p = plan(choices, backend, catalog, interface, channel)
    except (BuildError, ConnectorError, ValueError, IndexError) as e:
        print(f"\nCan't build: {e}", file=sys.stderr)
        return 2

    print("\nSelf-testing...")
    failed = False
    for c, params in p["picked"]:
        probs = self_test(c, params)
        print(f"  {'ok  ' if not probs else 'FAIL'} {c.name}" + ("" if not probs else ": " + "; ".join(probs)))
        failed |= bool(probs)
    if failed:
        print("\nFix the problems above first.", file=sys.stderr)
        return 3

    print("\nPlan:")
    for c, params in p["picked"]:
        extra = ", ".join(f"{k}={v}" for k, v in params.items() if v not in (None, ""))
        print(f"  + {c.name}" + (f" ({extra})" if extra else ""))
    if p["can_backend"]:
        print(f"  CAN: {p['can_backend']} at {p['bitrate'] // 1000} kbit/s, "
              + ("OBD-II requests on" if p["needs_tx"] else "listen-only"))
    if not a.yes and not a.dry_run and not a.add:
        if _ask("\nWrite these files?", "Y").lower() not in ("y", "yes"):
            print("Nothing written.")
            return 0
    written = write(p, Path(a.config), Path(a.out), Path(a.firmware_dir), a.dry_run)
    print("\nWrote:\n  " + "\n  ".join(written))
    if not a.dry_run:
        print(f"\nNext: follow {Path(a.out) / 'SETUP.md'}, then `python -m aac.cli engine` with the key on.")
        if p["can_backend"] == "sim":
            print("Simulator build: try `python -m aac.cli engine` right now.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
