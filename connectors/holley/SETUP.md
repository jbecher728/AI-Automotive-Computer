## Holley EFI

1. **Set the CAN output to Racepak** in Holley's EFI software: *System ICF → Basic I/O → CAN Bus*, set the CAN bus you'll use to **Racepak**. On HP/Terminator X that's CAN Bus 1 (J1A). Dominator and Terminator X Max have CAN Bus 2 on J3, which keeps CAN Bus 1 free for Holley's own displays. Save, send to the ECU, and power-cycle.
   - Some setups need the ECU **serial number** entered in the Racepak settings too. It's printed on the ECU label.
2. **Wire CAN:** CAN high (yellow) and CAN low (green) to our transceiver or adapter. Holley's harness has 2-pin and 4-pin CAN connectors; Holley's Racepak adapter harness (199R11983) is the tidy way to do it. The bus needs a 120 Ω terminator at each end.
3. **Bitrate:** 1 Mbit/s for Racepak mode (already set by the builder).
4. **Optional:** put the serial number in the builder (`--add holley:serial=123456`) so only that ECU is read.
5. **Check it:** `python -m aac.cli engine` with the key on. `python -m aac.cli can-ids` should list IDs starting `1E0` (29-bit).

Holley's native protocol (the one their own displays use) is a different layout. This connector reads the Racepak output only.
