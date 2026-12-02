## Chrysler/Jeep 1991–95 SBEC (OBD1)

1. Build the Arduino Nano bridge: sketch in `firmware/xj_bridge`, wiring and walkthrough in [xj-scanner](https://github.com/MZULALI/xj-scanner). **Never connect anything to cavity 6 of the diagnostic plug: it's 12 V.**
2. Plug the Nano into the computer running the MCP server by USB.
3. **Check it:** `python -m aac.cli engine` with the key on.
