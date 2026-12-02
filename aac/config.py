"""Loads aac.yaml. Every key has a default, so a missing file runs the simulator."""

from __future__ import annotations

import copy
import os
from pathlib import Path

DEFAULTS = {
    "car_name": "my car",
    "box": {
        "url": "sim",              # "sim", or the ESP32, e.g. http://aac.local
        "token": "change-this-token",
        "timeout": 4.0,
    },
    "engine": {
        "adapter": "demo",         # none | demo | obd2 | xj_sbec
        "port": "auto",
    },
    "can": {
        # none | box (the ESP32's CAN port) | python-can (adapter on this computer) | sim
        "backend": "none",
        # python-can only: which adapter. socketcan/can0 on a Pi with a CAN HAT;
        # slcan + /dev/ttyACM0 for a CANable; pcan, kvaser, gs_usb, vector...
        "interface": "socketcan",
        "channel": "can0",
        "bitrate": 500000,
        # A DBC file for your car (github.com/commaai/opendbc) to decode signals by name.
        "dbc": "",
        # python-can only. The ESP32 box uses its own copy of these, in config.h.
        "tx_enabled": False,
        "obd_enabled": True,
        "max_frames_per_sec": 50,
        "raw_tx_allow": [],
        "actions": {},
        "speed": {"id": 0},
    },
    "policy": {
        "allow_remote_start": True,
        # Tools that do nothing until called again with confirm=true, so the AI
        # has to check with you first.
        "confirm": ["start_engine", "stop_engine", "clear_fault_codes", "can_send_frame", "can_send_signal"],
        # If engine data shows the car moving faster than this, refuse anything
        # that touches the ignition. Needs an engine adapter that reports speed.
        "moving_mph": 2,
        "start_wait_seconds": 15,
    },
    "server": {
        "host": "127.0.0.1",
        "port": 8765,
        # Remote AI clients (ChatGPT, Grok, a phone) must send
        # "Authorization: Bearer <this>". Leave empty only on a trusted network.
        "http_token": "",
        # Extra Host headers to accept, e.g. your tunnel's hostname.
        "allowed_hosts": [],
    },
    "audit_log": "logs/aac_audit.jsonl",
}


def _merge(base: dict, override: dict) -> dict:
    out = copy.deepcopy(base)
    for k, v in (override or {}).items():
        out[k] = _merge(out[k], v) if isinstance(v, dict) and isinstance(out.get(k), dict) else v
    return out


def load(path: str | None = None) -> dict:
    path = path or os.environ.get("AAC_CONFIG") or "aac.yaml"
    p = Path(path)
    if not p.exists():
        return copy.deepcopy(DEFAULTS)
    import yaml
    with p.open() as f:
        return _merge(DEFAULTS, yaml.safe_load(f) or {})
