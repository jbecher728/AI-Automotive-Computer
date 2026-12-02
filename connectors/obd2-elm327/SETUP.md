## OBD-II through an ELM327

1. Plug the adapter into the OBD-II port and into the computer running the MCP server (USB), or pair it (Bluetooth), or join its Wi-Fi.
2. If `auto` doesn't find it, set `port:` to the serial device, e.g. `/dev/ttyUSB0`, or `socket://192.168.0.10:35000` for Wi-Fi adapters.
3. **Check it:** `python -m aac.cli engine` with the key on.
