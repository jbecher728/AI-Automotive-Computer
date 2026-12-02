"""The car, as the AI sees it: every tool's behaviour, the policy and the audit log.

server.py only registers these methods as MCP tools, so this is the file to read
(and test) to know what an AI can and can't do. The relay box enforces its own
hard limits on top of all of this.
"""

from __future__ import annotations

import json
import time
from datetime import datetime, timezone
from pathlib import Path

from .box import BoxError, open_box
from .engine import EngineError, open_engine
from .sim import ROLES

IGNITION_ROLES = ("ignition", "accessory", "starter")


class Car:
    def __init__(self, cfg: dict, box=None, engine=None, sleep=time.sleep):
        self.cfg = cfg
        self.policy = cfg["policy"]
        self.box = box if box is not None else open_box(cfg["box"])
        self.engine = engine if engine is not None else open_engine(cfg["engine"], self.box)
        self.sleep = sleep
        self.audit_path = Path(cfg["audit_log"]) if cfg.get("audit_log") else None

    # ---- helpers ---------------------------------------------------------------

    def _audit(self, tool: str, args: dict, result: dict) -> dict:
        if self.audit_path:
            try:
                self.audit_path.parent.mkdir(parents=True, exist_ok=True)
                entry = {"time": datetime.now(timezone.utc).isoformat(timespec="seconds"),
                         "tool": tool, "args": args, "result": result}
                with self.audit_path.open("a") as f:
                    f.write(json.dumps(entry) + "\n")
            except OSError:
                pass
        return result

    def _channels(self) -> list[dict]:
        st = self.box.status()
        for c in st.get("channels", []):
            r = c.get("role", 0)
            c["role"] = ROLES[r] if isinstance(r, int) and 0 <= r < len(ROLES) else str(r)
        return st.get("channels", [])

    def _by_role(self, role: str) -> dict | None:
        return next((c for c in self._channels() if c["role"] == role), None)

    def _needs_confirm(self, tool: str, confirm: bool) -> dict | None:
        if tool in self.policy.get("confirm", []) and not confirm:
            return {"ok": False, "needs_confirmation": True,
                    "error": f"{tool} changes the real car. Ask the person to confirm, "
                             "then call it again with confirm=true."}
        return None

    def _moving(self) -> dict | None:
        """Refuse ignition changes while the car is moving (when we can tell)."""
        try:
            speed = self.engine.summary().get("speed_mph")
        except Exception:
            speed = None
        limit = float(self.policy.get("moving_mph", 2))
        if speed is not None and speed > limit:
            return {"ok": False, "error": f"refused: the car is moving ({speed} mph). "
                                          "Ignition commands only work while it's stopped."}
        return None

    def _guarded(self, tool: str, args: dict, fn) -> dict:
        try:
            result = fn()
        except (BoxError, EngineError) as e:
            result = {"ok": False, "error": str(e)}
        return self._audit(tool, args, result)

    # ---- tools: reading --------------------------------------------------------

    def car_status(self) -> dict:
        def run():
            st = self.box.status()
            st["channels"] = self._channels()
            st["car_name"] = self.cfg.get("car_name")
            if self.engine.name != "none":
                try:
                    st["engine_data"] = self.engine.read(
                        ["rpm", "speed_mph", "coolant_f", "battery_v", "fuel_level_pct"])
                except EngineError as e:
                    st["engine_data_error"] = str(e)
            return st
        try:
            return run()
        except BoxError as e:
            return {"ok": False, "error": str(e)}

    def list_controls(self) -> dict:
        try:
            chans = self._channels()
        except BoxError as e:
            return {"ok": False, "error": str(e)}
        return {"ok": True, "controls": [
            {"name": c["name"], "role": c["role"], "kind": c["kind"], "on": c["on"],
             "max_seconds": round(c["max_ms"] / 1000, 1) if c["max_ms"] else None}
            for c in chans if c["role"] != "starter"]}

    def read_engine_data(self, names: list[str] | None = None) -> dict:
        try:
            return {"ok": True, "adapter": self.engine.name, "data": self.engine.read(names)}
        except EngineError as e:
            return {"ok": False, "error": str(e)}

    def read_fault_codes(self) -> dict:
        try:
            return {"ok": True, "adapter": self.engine.name, "codes": self.engine.codes()}
        except EngineError as e:
            return {"ok": False, "error": str(e)}

    # ---- tools: generic relay control -----------------------------------------

    def set_control(self, name: str, on: bool) -> dict:
        args = {"name": name, "on": on}

        def run():
            ch = next((c for c in self._channels() if c["name"] == name), None)
            if ch is None:
                return {"ok": False, "error": f"no control named {name!r}; call list_controls"}
            if on and ch["role"] in IGNITION_ROLES:
                refused = self._moving()
                if refused:
                    return refused
            return self.box.set(name, on)
        return self._guarded("set_control", args, run)

    def press_control(self, name: str, seconds: float) -> dict:
        args = {"name": name, "seconds": seconds}
        return self._guarded("press_control", args, lambda: self.box.pulse(name, int(seconds * 1000)))

    # ---- tools: named shortcuts -------------------------------------------------

    def _role_press(self, tool: str, role: str, seconds: float | None) -> dict:
        def run():
            ch = self._by_role(role)
            if ch is None:
                return {"ok": False, "error": f"this car has no {role.replace('_', ' ')} control wired"}
            ms = ch["max_ms"] if seconds is None else int(seconds * 1000)
            return self.box.pulse(ch["name"], ms)
        return self._guarded(tool, {"seconds": seconds}, run)

    def _role_set(self, tool: str, role: str, on: bool) -> dict:
        def run():
            ch = self._by_role(role)
            if ch is None:
                return {"ok": False, "error": f"this car has no {role} control wired"}
            return self.box.set(ch["name"], on)
        return self._guarded(tool, {"on": on}, run)

    def lock_doors(self) -> dict:
        return self._role_press("lock_doors", "lock", None)

    def unlock_doors(self) -> dict:
        return self._role_press("unlock_doors", "unlock", None)

    def move_windows(self, direction: str, seconds: float | None = None) -> dict:
        if direction not in ("up", "down"):
            return {"ok": False, "error": "direction must be 'up' or 'down'"}
        return self._role_press("move_windows", f"window_{direction}", seconds)

    def headlights(self, on: bool) -> dict:
        return self._role_set("headlights", "lights", on)

    def wipers(self, on: bool) -> dict:
        return self._role_set("wipers", "wipers", on)

    def honk(self, seconds: float = 0.4) -> dict:
        return self._role_press("honk", "horn", seconds)

    # ---- tools: the engine ------------------------------------------------------

    def start_engine(self, confirm: bool = False) -> dict:
        args = {"confirm": confirm}
        if not self.policy.get("allow_remote_start", True):
            return self._audit("start_engine", args, {"ok": False, "error": "remote start is turned off in aac.yaml"})
        ask = self._needs_confirm("start_engine", confirm)
        if ask:
            return ask

        def run():
            refused = self._moving()
            if refused:
                return refused
            r = self.box.start()
            if not r.get("ok"):
                return r
            deadline = float(self.policy.get("start_wait_seconds", 15))
            waited = 0.0
            while waited < deadline:
                self.sleep(0.25)
                waited += 0.25
                st = self.box.status()
                if st.get("start_phase") in ("running", "failed", "idle"):
                    break
            ok = st.get("start_phase") == "running"
            return {"ok": ok, "message" if ok else "error": st.get("last_event"),
                    "battery_v": st.get("battery_v"),
                    "remote_run_minutes_left": round(st.get("remote_run_seconds_left", 0) / 60, 1)}
        return self._guarded("start_engine", args, run)

    def stop_engine(self, confirm: bool = False) -> dict:
        args = {"confirm": confirm}
        ask = self._needs_confirm("stop_engine", confirm)
        if ask:
            return ask

        def run():
            refused = self._moving()
            return refused or self.box.stop()
        return self._guarded("stop_engine", args, run)

    def extend_run_time(self) -> dict:
        return self._guarded("extend_run_time", {}, self.box.keepalive)

    def emergency_stop(self) -> dict:
        return self._guarded("emergency_stop", {}, self.box.estop)

    def clear_fault_codes(self, confirm: bool = False) -> dict:
        ask = self._needs_confirm("clear_fault_codes", confirm)
        if ask:
            return ask

        def run():
            if not hasattr(self.engine, "clear_codes"):
                return {"ok": False, "error": f"the {self.engine.name} adapter can't clear codes"}
            return {"ok": True, "message": self.engine.clear_codes()}
        return self._guarded("clear_fault_codes", {"confirm": confirm}, run)
