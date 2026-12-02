## rusEFI (and FOME / epicEFI)

1. **Turn on the broadcast** in TunerStudio: in the CAN settings (names vary by firmware version), enable the rusEFI CAN broadcast (the "verbose" stream) with base ID **0x200**, the default. Some boards ship with it on.
2. **Wire CAN:** CANH and CANL from the ECU's CAN pins (see your board's pinout on wiki.rusefi.com) to our transceiver or adapter, with a 120 Ω terminator at each end of the bus.
3. **Bitrate:** 500 kbit/s (the default; already set by the builder). If you changed the rusEFI CAN speed, change `can.bitrate` and `CAN_BITRATE` to match.
4. **Check it:** `python -m aac.cli engine` with the key on. `python -m aac.cli can-ids` should list 200–20B.
