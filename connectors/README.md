# Connectors

Each folder here is one integration you can add with the builder:

```sh
python -m aac.build                 # wizard
python -m aac.build --list          # this table, from the manifests
python -m aac.build --add megasquirt --can box
```

| Connector | ECU / source | Bus | Notes |
|---|---|---|---|
| `megasquirt` | MegaSquirt MS2, MS3, MS3-Pro, MicroSquirt, MSPNP | CAN 500k | Simplified Dash Broadcast, base 0x5E8. MS2/Extra 3.4+ or MS3 1.4+ |
| `haltech` | Haltech Elite, Nexus | CAN 1M | Haltech's published broadcast |
| `speeduino` | Speeduino on Teensy/STM32 | CAN 500k | Speeduino's broadcast in Haltech mode |
| `rusefi` | rusEFI, FOME, epicEFI boards | CAN 500k | rusEFI's official verbose-broadcast DBC |
| `holley` | Holley HP, Dominator, Terminator X / X Max, Sniper | CAN 1M, 29-bit | Racepak output mode; optional `serial=` |
| `obd2-can` | Any CAN OBD-II car (most 2008+) | CAN 500k | Asks the ECU; turns on OBD-only transmit |
| `obd2-elm327` | Any OBD-II car (1996+) | USB/BT/Wi-Fi | ELM327 adapter |
| `chrysler-sbec` | Chrysler/Jeep 1991–95 SBEC (OBD1) | USB | xj-scanner Nano bridge |

You can combine them: an aftermarket ECU plus `obd2-elm327` for a transmission controller, say. Each value comes from the first connector that has it. CAN connectors you combine must share a bus speed; the builder tells you if they don't.

All ECU connectors are **read-only**. They decode what the ECU already broadcasts and never send it anything. Tuning stays in TunerStudio, Holley EFI, NSP and so on, on purpose.

## What every connector reports

Standard names, the same whichever ECU is fitted: `rpm`, `speed_mph`, `map_kpa`, `throttle_pct`, `coolant_f`, `intake_air_f`, `afr`, `afr_target`, `lambda`, `timing_deg`, `injector_pw_ms`, `injector_duty_pct`, `battery_v`, `oil_pressure_psi`, `fuel_pressure_psi`, `knock_retard_deg`, `gear` and more (the full list is `STANDARD` in `aac/connectors.py`). The ECU's own signal names are available too, through `can_decode` (the builder points `can.dbc` at the connector's DBC).

## Adding a connector

1. Make a folder: `connectors/<id>/`.
2. Write `connector.yaml`:

   ```yaml
   id: myecu
   name: My ECU (models...)
   category: ecu
   kind: can_broadcast          # or builtin (wraps an adapter in aac/engine)
   summary: One line for the builder's list.
   can:
     bitrate: 500000
     extended: false            # 29-bit IDs?
     dbc: myecu.dbc             # OR  decoder: decoder.py  (see holley/)
     default_base_id: 0x600     # only if the ECU lets users move its base ID
   params:                      # settings the builder asks for
     base_id: {default: 0x600, help: Change only if you moved the base ID.}
   signals:                     # standard name: Message.Signal, with a unit conversion if needed
     rpm: ENGINE1.RPM
     coolant_f: {signal: ENGINE2.CLT, convert: c_to_f}
   speed: speed_mph             # which standard signal is vehicle speed (for the box's moving guard)
   sim: {rpm: 850, coolant_f: 190}  # values for the self-test and the simulator
   sources: [where the protocol comes from]
   ```

   Conversions: `none`, `c_to_f`, `k_to_f`, `kph_to_mph`, `mps_to_mph`, `kpa_to_psi`, `lambda_to_afr`.
3. Add the DBC, or a `decoder.py` with a `Decoder(params)` class that has `decode(frame) -> dict`, `encode(values) -> [frames]` and `speed_signal() -> dict`, when the protocol can't be described by a DBC (Holley puts the ECU's serial number in the ID).
4. Write `SETUP.md`: how to turn the broadcast on in the ECU's software, wiring, termination, how to check it.
5. Run `python -m aac.build --check` and `pytest`. Add a test with **known bytes from the protocol's own documentation**, and a real capture if you have one (`holley/samples/`).

Only add a protocol you can source: the ECU maker's documentation, the ECU's own open-source code, or a real capture. A wrong scale or byte order gives the AI confident wrong numbers.

## Where these came from

- **MegaSquirt:** the official *Megasquirt CAN Broadcast* spec (msextra.com), section 1, cross-checked with rusEFI's MegaSquirt emitter. DBC written for this project.
- **Haltech / Speeduino:** Haltech's published broadcast protocol, as implemented by rusEFI (`can_dash_haltech.cpp`) and Speeduino (`comms_CAN.cpp`). Both are big-endian. rusEFI's `can_dash_haltech.dbc` lists the signals but marks them little-endian, which doesn't match either emitter, so the DBC here is our own, big-endian.
- **rusEFI:** `rusEFI_CAN_verbose.dbc` from [rusefi/rusefi](https://github.com/rusefi/rusefi), GPLv3, unchanged.
- **Holley:** the Holley/Racepak monitor-packet layout from the NHRA EFI Specifications, via [350SBC/AutoDashBackEnd](https://github.com/350SBC/AutoDashBackEnd) (MIT). It's checked against that project's real capture, an excerpt of which is in `holley/samples/`.
- [OpenECU Alliance](https://github.com/ClassicMiniDIY/OECUASpecs) has community protocol files for more ECUs (AEM, ECUMaster, Emtron, MaxxECU, Syvecs). They're a good starting point for new connectors, but check each against a primary source: their MegaSquirt file, for example, doesn't match MegaSquirt's own spec.
