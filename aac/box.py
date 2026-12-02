"""Talking to the relay box: the real ESP32 over HTTP, or the simulator."""

from __future__ import annotations

import json
import urllib.error
import urllib.parse
import urllib.request


class BoxError(Exception):
    pass


class Esp32Box:
    """Client for the ESP32 firmware's JSON API (firmware/aac_esp32)."""

    def __init__(self, url: str, token: str, timeout: float = 4.0):
        self.url = url.rstrip("/")
        self.token = token
        self.timeout = timeout

    def _call(self, method: str, path: str, **params) -> dict:
        query = urllib.parse.urlencode(params)
        req = urllib.request.Request(
            f"{self.url}/api/{path}" + (f"?{query}" if query else ""),
            method=method,
            data=b"" if method == "POST" else None,
            headers={"Authorization": f"Bearer {self.token}"},
        )
        try:
            with urllib.request.urlopen(req, timeout=self.timeout) as r:
                return json.loads(r.read())
        except urllib.error.HTTPError as e:
            # 409 = the box refused (interlock); the body says why.
            try:
                return json.loads(e.read())
            except ValueError:
                raise BoxError(f"box answered HTTP {e.code}") from e
        except (urllib.error.URLError, TimeoutError, OSError) as e:
            raise BoxError(f"can't reach the relay box at {self.url}: {e}") from e

    def status(self) -> dict:
        return self._call("GET", "status")

    def set(self, ch: str, on: bool) -> dict:
        return self._call("POST", "set", ch=ch, on=int(bool(on)))

    def pulse(self, ch: str, ms: int) -> dict:
        return self._call("POST", "pulse", ch=ch, ms=int(ms))

    def start(self) -> dict:
        return self._call("POST", "start")

    def stop(self) -> dict:
        return self._call("POST", "stop")

    def keepalive(self) -> dict:
        return self._call("POST", "keepalive")

    def estop(self) -> dict:
        return self._call("POST", "estop")


def open_box(cfg: dict):
    url = str(cfg.get("url", "sim"))
    if url == "sim":
        from .sim import SimBox
        return SimBox(will_start=cfg.get("sim_will_start", True))
    return Esp32Box(url, cfg.get("token", ""), float(cfg.get("timeout", 4.0)))
