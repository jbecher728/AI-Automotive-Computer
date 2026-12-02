## Haltech

1. **Firmware:** Haltech lists full broadcast support from Nexus firmware 1.24 and Elite 3.10. Update in NSP if you're older.
2. **Wire CAN:** use a CAN connector on the Haltech harness (the same one a Haltech dash plugs into). CANH and CANL go to our transceiver or CAN adapter. Use a Haltech CAN hub or splitter if all ports are in use.
3. **Termination:** a Haltech CAN network is terminated by the ECU and the last device. If our box is the last device, it needs a 120 Ω terminator. Otherwise, remove the one on our transceiver board.
4. **Bitrate:** 1 Mbit/s (already set by the builder).
5. **Check it:** `python -m aac.cli engine` with the key on. `python -m aac.cli can-ids` should list 360, 361, 362, 368, 370, 372 and 3E0, among others.

Haltech's broadcast is fixed: no setting to turn on. If nothing shows up, it's wiring, termination or bitrate.
