"""Command line, for testing the box without an AI.

    python -m aac.cli status
    python -m aac.cli lock | unlock | lights on | wipers off | windows up 3
    python -m aac.cli set <name> on|off      python -m aac.cli press <name> <seconds>
    python -m aac.cli start | stop | keepalive | estop
    python -m aac.cli engine | codes
    python -m aac.cli can | can-ids | can-capture 3 | obd 010C | vin
    python -m aac.cli can-action can_lock | can-send 2A0 01
    python -m aac.cli --sim demo             # run a scripted tour on the simulator
"""

from __future__ import annotations

import argparse
import json
import sys
import time

from . import config as config_mod
from .car import Car


def _onoff(v: str) -> bool:
    if v.lower() in ("on", "1", "true", "yes"):
        return True
    if v.lower() in ("off", "0", "false", "no"):
        return False
    raise SystemExit(f"expected on or off, got {v!r}")


def main(argv=None) -> None:
    ap = argparse.ArgumentParser(description="AI Automotive Computer command line")
    ap.add_argument("--config")
    ap.add_argument("--sim", action="store_true", help="use the simulator")
    ap.add_argument("cmd")
    ap.add_argument("args", nargs="*")
    a = ap.parse_args(argv)
    cfg = config_mod.load(a.config)
    if a.sim:
        cfg["box"]["url"], cfg["engine"]["adapter"], cfg["can"]["backend"] = "sim", "demo", "sim"
    car = Car(cfg)
    x = a.args

    commands = {
        "status": lambda: car.car_status(),
        "controls": lambda: car.list_controls(),
        "lock": lambda: car.lock_doors(),
        "unlock": lambda: car.unlock_doors(),
        "lights": lambda: car.headlights(_onoff(x[0])),
        "wipers": lambda: car.wipers(_onoff(x[0])),
        "windows": lambda: car.move_windows(x[0], float(x[1]) if len(x) > 1 else None),
        "horn": lambda: car.honk(float(x[0]) if x else 0.4),
        "set": lambda: car.set_control(x[0], _onoff(x[1])),
        "press": lambda: car.press_control(x[0], float(x[1])),
        "start": lambda: car.start_engine(confirm=True),
        "stop": lambda: car.stop_engine(confirm=True),
        "keepalive": lambda: car.extend_run_time(),
        "estop": lambda: car.emergency_stop(),
        "engine": lambda: car.read_engine_data(x or None),
        "codes": lambda: car.read_fault_codes(),
        "can": lambda: car.can_status(),
        "can-ids": lambda: car.can_list_ids(),
        "can-capture": lambda: car.can_capture(float(x[0]) if x else 2.0),
        "can-send": lambda: car.can_send_frame(x[0], x[1], confirm=True),
        "can-action": lambda: car.can_action(x[0]),
        "obd": lambda: car.obd_query(x[0], x[1] if len(x) > 1 else "7DF"),
        "vin": lambda: car.read_vin(),
    }
    if a.cmd == "demo":
        for label, fn in [("unlock", car.unlock_doors), ("lights on", lambda: car.headlights(True)),
                          ("start", lambda: car.start_engine(True)), ("status", car.car_status),
                          ("stop", lambda: car.stop_engine(True)), ("lock", car.lock_doors)]:
            print(f"> {label}")
            print(json.dumps(fn(), indent=2))
            time.sleep(0.7)
        return
    if a.cmd not in commands:
        sys.exit(f"unknown command {a.cmd!r}. Try: {', '.join(commands)}, demo")
    try:
        print(json.dumps(commands[a.cmd](), indent=2))
    except IndexError:
        sys.exit(f"{a.cmd} needs more arguments; see python -m aac.cli --help")


if __name__ == "__main__":
    main()
