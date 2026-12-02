# Connecting an AI

The server speaks MCP two ways:

- **stdio**, for apps on the same computer: Claude Desktop, Claude Code, Cursor, Codex CLI, LM Studio, Goose.
- **Streamable HTTP** (`--http`), for anything else: cloud AIs (ChatGPT, Grok), a phone, an AI on another machine.

In the examples below, replace `/path/to/aac` with where you cloned the repo. Add `--sim` to any of them to try it against the simulator.

## Claude Desktop

Settings → Developer → Edit Config, then add:

```json
{
  "mcpServers": {
    "car": {
      "command": "/path/to/aac/.venv/bin/python",
      "args": ["-m", "aac.server", "--config", "/path/to/aac/aac.yaml"],
      "cwd": "/path/to/aac"
    }
  }
}
```

## Claude Code

```sh
claude mcp add car -- /path/to/aac/.venv/bin/python -m aac.server --config /path/to/aac/aac.yaml
```

## Codex CLI

In `~/.codex/config.toml`:

```toml
[mcp_servers.car]
command = "/path/to/aac/.venv/bin/python"
args = ["-m", "aac.server", "--config", "/path/to/aac/aac.yaml"]
```

## Cloud AIs (ChatGPT, Grok, Claude on the web or phone)

These run in the cloud, so they need an HTTPS address that reaches your MCP server.

1. In `aac.yaml`, set a long `server.http_token`.
2. Run `python -m aac.server --http` on the in-car computer (or at home).
3. Put a tunnel in front of it. Either:
   - **Cloudflare Tunnel:** `cloudflared tunnel --url http://127.0.0.1:8765`. Add the hostname it gives you to `server.allowed_hosts`.
   - **Tailscale Funnel:** `tailscale funnel 8765`. Add the `*.ts.net` name to `server.allowed_hosts`.
4. In the AI app, add a custom connector (MCP server) with URL `https://<your-hostname>/mcp` and the header `Authorization: Bearer <http_token>`. Where an app only supports OAuth connectors, put an OAuth-capable proxy in front of the server instead. Never run it without auth.

Anyone with that URL and token can unlock your car. Rotate the token if it leaks, and keep the ESP32 itself off the internet: only the MCP server should be reachable.

## Local models

Any MCP-capable local client (LM Studio, Open WebUI with mcpo, Goose with Ollama) can use the stdio config above. Smaller models are worse at following the "ask before confirm=true" rule, which is why the hard limits live on the ESP32.
