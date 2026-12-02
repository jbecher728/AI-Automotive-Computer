"""The MCP server: how any AI gets the car's tools.

    python -m aac.server                      # stdio: Claude Desktop, Claude Code, Cursor, Codex...
    python -m aac.server --http               # Streamable HTTP on server.host:server.port
    python -m aac.server --config my.yaml

Over HTTP, clients must send "Authorization: Bearer <server.http_token>".
Put it behind HTTPS (a Cloudflare or Tailscale tunnel) before giving it to a
cloud AI like ChatGPT or Grok; see docs/connect-ai.md.
"""

from __future__ import annotations

import argparse
import hmac
import sys

from mcp.server.mcpserver import MCPServer
from mcp.types import ToolAnnotations

from . import config as config_mod
from .car import Car

INSTRUCTIONS = """\
You are connected to a real car through the AI Automotive Computer: a relay box
wired into its switches, plus (if configured) its engine computer.

- Call car_status first to see what is wired and what state the car is in.
- Everything except the read_* and status tools moves something real. Say what
  you are about to do before you do it.
- start_engine, stop_engine and clear_fault_codes need confirm=true. Ask the
  person first; never set confirm=true on your own.
- A remote-started engine switches itself off after the run timer (usually 15
  minutes) unless extend_run_time is called.
- If anything looks wrong, call emergency_stop: it releases every relay.
- CAN bus: reading (can_capture, can_list_ids, obd_query, can_decode) is safe.
  To find an unknown signal: can_record_baseline while nothing is touched, then
  ask the person to press the button and call can_find_changes. Never invent
  frames to send: can_send_frame needs confirm=true and only works for IDs the
  owner allow-listed; prefer can_action, which the owner set up.
- Report what the data shows; don't guess at a diagnosis.
"""

READ = ToolAnnotations(read_only_hint=True, destructive_hint=False, idempotent_hint=True, open_world_hint=False)
ACT = ToolAnnotations(read_only_hint=False, destructive_hint=False, idempotent_hint=True, open_world_hint=False)
RISKY = ToolAnnotations(read_only_hint=False, destructive_hint=True, idempotent_hint=False, open_world_hint=False)


def build_server(car: Car) -> MCPServer:
    mcp = MCPServer(name="ai-automotive-computer", instructions=INSTRUCTIONS)

    @mcp.tool(annotations=READ)
    def car_status() -> dict:
        """Battery voltage, whether the engine runs, the start sequence's state, the remote
        run timer, every relay channel and (if an engine adapter is set) rpm, speed and coolant."""
        return car.car_status()

    @mcp.tool(annotations=READ)
    def list_controls() -> dict:
        """The car's controls (relay channels): name, what it does, latch or momentary, on/off."""
        return car.list_controls()

    @mcp.tool(annotations=READ)
    def read_engine_data(names: list[str] | None = None) -> dict:
        """Live data from the engine computer: rpm, speed_mph, coolant_f, battery_v, throttle,
        fuel trims and more, depending on the car. Pass names to read only some."""
        return car.read_engine_data(names)

    @mcp.tool(annotations=READ)
    def read_fault_codes() -> dict:
        """Stored trouble codes from the engine computer, with descriptions."""
        return car.read_fault_codes()

    @mcp.tool(annotations=ACT)
    def lock_doors() -> dict:
        """Lock the doors (one press of the lock button)."""
        return car.lock_doors()

    @mcp.tool(annotations=ACT)
    def unlock_doors() -> dict:
        """Unlock the doors (one press of the unlock button)."""
        return car.unlock_doors()

    @mcp.tool(annotations=ACT)
    def move_windows(direction: str, seconds: float | None = None) -> dict:
        """Run the windows 'up' or 'down' for `seconds` (default: all the way, the box's limit)."""
        return car.move_windows(direction, seconds)

    @mcp.tool(annotations=ACT)
    def headlights(on: bool) -> dict:
        """Headlights on or off."""
        return car.headlights(on)

    @mcp.tool(annotations=ACT)
    def wipers(on: bool) -> dict:
        """Windshield wipers on or off."""
        return car.wipers(on)

    @mcp.tool(annotations=ACT)
    def honk(seconds: float = 0.4) -> dict:
        """Sound the horn briefly (if a horn channel is wired)."""
        return car.honk(seconds)

    @mcp.tool(annotations=RISKY)
    def set_control(name: str, on: bool) -> dict:
        """Switch any control by name (see list_controls). Momentary controls give one press.
        The starter can't be used here; use start_engine."""
        return car.set_control(name, on)

    @mcp.tool(annotations=RISKY)
    def press_control(name: str, seconds: float) -> dict:
        """Hold a control for `seconds`, then release. The box caps each control's press length."""
        return car.press_control(name, seconds)

    @mcp.tool(annotations=RISKY)
    def start_engine(confirm: bool = False) -> dict:
        """Remote-start the engine: ignition on, fuel prime, one timed crank, then check it runs.
        Waits for the result. Requires confirm=true after the person has agreed."""
        return car.start_engine(confirm)

    @mcp.tool(annotations=RISKY)
    def stop_engine(confirm: bool = False) -> dict:
        """Switch off a remote-started engine. Requires confirm=true after the person has agreed."""
        return car.stop_engine(confirm)

    @mcp.tool(annotations=ACT)
    def extend_run_time() -> dict:
        """Reset the remote run timer so a remote-started engine keeps running (usually 15 more minutes)."""
        return car.extend_run_time()

    @mcp.tool(annotations=RISKY)
    def emergency_stop() -> dict:
        """Release every relay at once: starter, ignition, windows, everything."""
        return car.emergency_stop()

    @mcp.tool(annotations=RISKY)
    def clear_fault_codes(confirm: bool = False) -> dict:
        """Erase stored trouble codes. Also resets learned fuel data / readiness monitors.
        Requires confirm=true after the person has agreed."""
        return car.clear_fault_codes(confirm)

    # ---- CAN bus -------------------------------------------------------------------

    @mcp.tool(annotations=READ)
    def can_status() -> dict:
        """CAN bus state: backend, listen-only or normal, bitrate, frame and error counters,
        vehicle speed (if a speed signal is set), named CAN actions, raw-send allow-list."""
        return car.can_status()

    @mcp.tool(annotations=READ)
    def can_list_ids() -> dict:
        """Every CAN ID seen since the last clear: last payload, count, period, which bytes just changed."""
        return car.can_list_ids()

    @mcp.tool(annotations=READ)
    def can_capture(seconds: float = 2.0, ids: list[str] | None = None, decode: bool = True) -> dict:
        """Record CAN traffic for `seconds` (max 30). Returns per-ID rate, distinct payloads and moving
        bytes; raw frames if few; DBC-decoded signals if a DBC is set. `ids` = hex IDs to keep."""
        return car.can_capture(seconds, ids, decode)

    @mcp.tool(annotations=READ)
    def can_record_baseline(seconds: float = 5.0) -> dict:
        """Step 1 of finding a signal: record traffic while nothing is touched."""
        return car.can_record_baseline(seconds)

    @mcp.tool(annotations=READ)
    def can_find_changes(seconds: float = 5.0, include_noisy: bool = False) -> dict:
        """Step 2: record while the person presses the button / opens the door, then list the
        IDs and bytes that took values never seen in the baseline."""
        return car.can_find_changes(seconds, include_noisy)

    @mcp.tool(annotations=READ)
    def can_decode(seconds: float = 1.0, messages: list[str] | None = None) -> dict:
        """Latest signal values by name, decoded with the car's DBC file."""
        return car.can_decode(seconds, messages)

    @mcp.tool(annotations=READ)
    def obd_query(request: str, ecu: str = "7DF") -> dict:
        """Raw OBD-II request over CAN, e.g. "010C" (rpm), "0100" (supported PIDs), "0902" (VIN).
        ecu: 7DF = all, 7E0-7E7 = one. Read-only services only."""
        return car.obd_query(request, ecu)

    @mcp.tool(annotations=READ)
    def read_vin() -> dict:
        """The car's VIN, over OBD-II on the CAN bus."""
        return car.read_vin()

    @mcp.tool(annotations=ACT)
    def can_action(name: str) -> dict:
        """Send a named CAN command (see can_status: actions). These were set up for this car."""
        return car.can_action(name)

    @mcp.tool(annotations=RISKY)
    def can_send_frame(id: str, data: str, ext: bool = False, confirm: bool = False) -> dict:
        """Send one raw CAN frame (hex id, hex data up to 8 bytes). Only allow-listed IDs, only when
        transmit is enabled. Requires confirm=true after the person has agreed to this exact frame."""
        return car.can_send_frame(id, data, ext, confirm)

    @mcp.tool(annotations=RISKY)
    def can_send_signal(message: str, signals: dict, confirm: bool = False) -> dict:
        """Encode signals with the DBC and send that message (same allow-list as can_send_frame).
        Requires confirm=true after the person has agreed."""
        return car.can_send_signal(message, signals, confirm)

    return mcp


class BearerAuth:
    """Tiny ASGI middleware: every HTTP request needs the right bearer token."""

    def __init__(self, app, token: str):
        self.app = app
        self.token = token.encode()

    async def __call__(self, scope, receive, send):
        if scope["type"] == "http":
            headers = dict(scope.get("headers") or [])
            got = headers.get(b"authorization", b"")
            if not hmac.compare_digest(got, b"Bearer " + self.token):
                await send({"type": "http.response.start", "status": 401,
                            "headers": [(b"content-type", b"application/json"),
                                        (b"www-authenticate", b"Bearer")]})
                await send({"type": "http.response.body", "body": b'{"error":"missing or wrong token"}'})
                return
        await self.app(scope, receive, send)


def run_http(mcp: MCPServer, cfg: dict) -> None:
    import uvicorn
    from mcp.server.transport_security import TransportSecuritySettings

    s = cfg["server"]
    hosts = [f"{h}:*" for h in ("127.0.0.1", "localhost", s["host"])] + list(s.get("allowed_hosts") or [])
    app = mcp.streamable_http_app(
        host=s["host"],
        transport_security=TransportSecuritySettings(
            enable_dns_rebinding_protection=True, allowed_hosts=hosts, allowed_origins=[]),
    )
    if s.get("http_token"):
        app = BearerAuth(app, s["http_token"])
    elif s["host"] not in ("127.0.0.1", "localhost"):
        sys.exit("Refusing to serve on a network address without server.http_token set in aac.yaml.")
    print(f"MCP endpoint: http://{s['host']}:{s['port']}/mcp", file=sys.stderr)
    uvicorn.run(app, host=s["host"], port=int(s["port"]), log_level="warning")


def main(argv=None) -> None:
    ap = argparse.ArgumentParser(description="AI Automotive Computer MCP server")
    ap.add_argument("--config", help="path to aac.yaml (default ./aac.yaml, or $AAC_CONFIG)")
    ap.add_argument("--http", action="store_true", help="serve Streamable HTTP instead of stdio")
    ap.add_argument("--sim", action="store_true", help="use the simulator, whatever aac.yaml says")
    a = ap.parse_args(argv)
    cfg = config_mod.load(a.config)
    if a.sim:
        cfg["box"]["url"] = "sim"
        cfg["can"]["backend"] = "sim"
        if cfg["engine"]["adapter"] != "none":
            cfg["engine"]["adapter"] = "demo"
    mcp = build_server(Car(cfg))
    if a.http:
        run_http(mcp, cfg)
    else:
        mcp.run("stdio")


if __name__ == "__main__":
    main()
