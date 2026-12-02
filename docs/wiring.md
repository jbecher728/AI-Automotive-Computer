# Wiring

## The rule: switch signals, not loads

A relay board's contacts are usually rated 10 A, but car circuits like the starter motor, window motors and headlights can pull far more, and the board's tracks are thin. So the relays should **close the same low-current circuit the car's own switch or button closes**. Then the car's existing relays and modules do the heavy lifting.

| Circuit | Where to tap | Notes |
|---|---|---|
| **Ignition (RUN)** | Ignition switch's RUN output, or the coil of the car's ignition/ASD relay | Relay **in parallel** with the key: relay closes = same as key in RUN. It can never cut a key-on engine. Some cars draw a lot on this wire: add an external 30–40 A automotive relay driven by the board relay. |
| **Starter** | Starter relay's coil (the wire from the key's START position) | Again in parallel with the key. On automatics, keep the factory park/neutral safety switch in the path, so cranking is impossible in gear. **Manual transmissions: don't wire remote start** unless you add a proper neutral-safety interlock. |
| **Accessory** | Key's ACC output | Optional. Some cars need it on with RUN for the climate fan. |
| **Lock / Unlock** | The lock switch's output to the body module, or the lock relay's coil | Usually a short ground or +12 V pulse. Measure what your switch does when pressed. |
| **Windows** | The window switch's output wires (up/down) | These often carry motor current directly on older cars. Drive an external automotive relay per direction, or use a body-module input on newer cars. |
| **Lights** | Headlight switch output, or headlight relay coil | |
| **Wipers** | Wiper switch LOW output | |
| **Horn** | Horn relay coil (the wire the horn button grounds) | |

**Immobilizers:** most cars after the late 1990s have a chipped key. Closing the ignition and starter circuits is not enough; the engine computer won't run without the key's transponder. Commercial remote starters use a bypass module for this. Pre-immobilizer cars (like the 1994 Jeep in the original video) don't need one.

**Newer cars (CAN bus):** locks, windows and lights may be commands on the CAN bus rather than wires. Add a CAN transceiver (SN65HVD230) to the ESP32 and use named CAN actions instead of relays. See [can.md](can.md). The relay approach still works on any wire you can find with a meter, and many builds mix the two.

## The box

```
car 12 V (constant, fused 5 A) ──▶ buck converter ──5 V──▶ ESP32 VIN + relay board VCC/JD-VCC
car ground ─────────────────────▶ buck GND ─────────────▶ ESP32 GND + relay board GND

ESP32 GPIO 16,17,18,19,21,22,23,25 ──▶ relay board IN1..IN8   (pins set in config.h)

car 12 V ──[100k]──┬──[22k]── ground
                   └──▶ ESP32 GPIO 34 (battery voltage; 15 V in = 2.7 V at the pin)

GPIO 27 (inhibit) ──▶ hidden switch or hood pin switch to ground (optional)
GPIO 4 / 13 (CAN TX/RX) ─▶ SN65HVD230 transceiver ─▶ CANH/CANL (OBD-II pins 6/14) (optional, see can.md)
GPIO -1 (run sense) ─▶ optocoupler from oil-pressure light or tach (optional)
```

- Use a **fused, constant 12 V feed** for the box, so it works with the key out. The ESP32 draws ~80 mA. On a car that sits for weeks, add a low-voltage cutoff or switch Wi-Fi to sleep.
- Many relay boards are **active-LOW**. `RELAY_ACTIVE_LOW` in `config.h` handles that. Boot-time glitches on GPIO 0, 2, 12 and 15 can briefly click relays, so the default table avoids them.
- Put a **flyback diode** across any external automotive relay coil you add (most come with one).
- **Calibrate battery voltage:** compare `battery_v` in the web panel with a multimeter, then set `BATTERY_CAL` to meter ÷ panel.

## Engine data

- **CAN cars (most 2008+):** set `can.backend` (see [can.md](can.md)) and `engine.adapter: can_obd2`. No ELM327 needed.
- **1996 and newer:** plug an ELM327 adapter into the OBD-II port, set `engine.adapter: obd2`. USB works best. For Bluetooth, pair it, then set `port` to the serial device. For Wi-Fi, use `socket://192.168.0.10:35000`.
- **1991–95 Chrysler/Jeep (SBEC, OBD1):** build the Arduino Nano bridge in `firmware/xj_bridge` (three wires to the 6-pin diagnostic plug), and set `engine.adapter: xj_sbec`. The full walkthrough is in [xj-scanner](https://github.com/MZULALI/xj-scanner). **Its cavity 6 is 12 V: never connect anything to it.**
