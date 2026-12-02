## MegaSquirt / MicroSquirt

1. **Firmware:** MS2/Extra 3.4.0 or newer (MS2, MicroSquirt, MSPNP2), or MS3 1.4.0 or newer. Older firmware has no dash broadcast; update it in TunerStudio first.
2. **Turn on broadcasting** in TunerStudio:
   - MS3: *CAN-bus/Testmodes → CAN Parameters*, set **Master Enable: On**.
   - Then *CAN-bus/Testmodes → Dash Broadcasting*, set **Enable: On** and **Configuration: Automatic**. Burn, then power-cycle the ECU.
3. **Wire CAN:** CANH and CANL from the ECU to the transceiver (or CAN adapter). MS3 / MS3-Pro / MicroSquirt pinouts are in your ECU's hardware manual. The bus needs a 120 Ω terminator at **each** end and no more: usually one at the ECU and one at our end.
4. **Bitrate:** 500 kbit/s (already set by the builder).
5. **Check it:** `python -m aac.cli engine` should show rpm, coolant and so on with the key on. If it's empty, run `python -m aac.cli can-ids`. You should see IDs 5E8–5EC. If you see nothing at all, check the wiring and termination.

Note: vehicle speed, EGT and knock are only filled in when the MS3 has those inputs. On MS2/MicroSquirt they read 0.
