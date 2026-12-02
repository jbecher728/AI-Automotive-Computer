## Speeduino

1. **Hardware:** CAN broadcasting needs a Speeduino board with a CAN-capable processor (Teensy 3.5/3.6/4.1 or STM32 boards such as the Black Pill-based ones) and a CAN transceiver. The classic Arduino Mega 2560 boards have no CAN.
2. **Firmware:** a recent release with the CAN broadcast option (2023 or later).
3. **Turn on broadcasting** in TunerStudio: open the CAN broadcast settings (menu names vary by firmware version; look under *Accessories* or *CAN*), enable broadcasting, and set the protocol to **Haltech**. Burn, then power-cycle.
4. **Wire CAN:** CANH and CANL from the board's CAN header to our transceiver or adapter, with a 120 Ω terminator at each end of the bus.
5. **Bitrate:** 500 kbit/s (Speeduino's fixed rate; already set by the builder).
6. **Check it:** `python -m aac.cli engine` with the key on. `python -m aac.cli can-ids` should list 360, 361, 362, 364, 368, 369, 370, 372 and 3E0.
