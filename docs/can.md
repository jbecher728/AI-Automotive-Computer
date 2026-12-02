# CAN bus

Most cars from about 2008 on (and many from 2003) run on CAN: the engine, transmission, body module, dash and doors talk to each other as short messages ("frames") on a shared pair of wires. Hooking into it gives the AI three things the relays can't:

1. **Engine data without an ELM327.** OBD-II over CAN: live data, trouble codes, VIN.
2. **Seeing the car.** Every message on the bus: speed, door states, lights, pedals, whatever your car broadcasts.
3. **Controlling the car without cutting wires**, where its locks, windows or lights are CAN commands. This is opt-in and allow-listed.

## Three ways to connect

| `can.backend` | Hardware | Who enforces the rules |
|---|---|---|
| `box` | The ESP32 relay box plus a 3.3 V transceiver (SN65HVD230, ~$3) | The ESP32 firmware (`can_logic.h`) |
| `python-can` | A CAN adapter on the computer: a Raspberry Pi CAN HAT (MCP2515, `socketcan`/`can0`), a CANable (`slcan`), PCAN, Kvaser, gs_usb... | `aac/can/core.py`, the same rules ported to Python |
| `sim` | None: a simulated car bus | `aac/can/core.py` |

### Wiring the ESP32 (`box`)

```
ESP32 GPIO 4  ──▶ transceiver CTX (TXD)
ESP32 GPIO 13 ──▶ transceiver CRX (RXD)
ESP32 3V3/GND ──▶ transceiver 3V3/GND
transceiver CANH ──▶ OBD-II pin 6
transceiver CANL ──▶ OBD-II pin 14
```

- **Remove the 120 Ω resistor** on the transceiver board, which usually sits across CANH/CANL and is often marked R2. The car's bus is already terminated at both ends, and a third terminator degrades it.
- Use a twisted pair for CANH/CANL, and keep it short.
- The OBD-II port is the easy place to tap, but on many newer cars (most 2018+ FCA, many VW/Audi, some Toyota) it sits behind a **gateway**. Through it you can do OBD-II, but you won't see body traffic or reach body modules. For those you tap a bus behind the gateway, for example at the body module or radio connector. Your car's wiring diagram shows which bus is where.
- Many cars have **several buses at different speeds**: powertrain at 500k, body/comfort at 125k or 250k. Set `CAN_BITRATE` (or `can.bitrate`) to match the one you tapped.

### python-can on a Raspberry Pi

```sh
sudo ip link set can0 up type can bitrate 500000 listen-only on   # listen-only at the interface level too
pip install python-can
```

In `aac.yaml`:

```yaml
can:
  backend: python-can
  interface: socketcan
  channel: can0
  bitrate: 500000
```

## Safety rules

| Rule | Default |
|---|---|
| **Listen-only.** The controller doesn't transmit or even acknowledge frames, so it can't disturb the car | On (`CAN_TX_ENABLED false` / `tx_enabled: false`) |
| OBD-II requests only use the standard diagnostic addresses (7DF, 7E0–7E7, 18DB33F1, 18DAxxF1) and read-only services (01, 02, 03, 06, 07, 09, 0A, plus 04 to clear codes). No UDS writes, no flashing, no security access | Enforced |
| Raw frames only go to IDs you allow-list | Empty list = raw sending off |
| Named actions (`CAN_ACTIONS` / `can.actions`) are the normal way to send. The AI picks one by name; it can't make up the bytes | None configured |
| Rate limit on everything sent | 50 frames/s |
| The inhibit switch blocks all sends (and clearing codes) | Enforced |
| A starter-role CAN action is never sent: starting only happens through the relay start sequence | Enforced |
| With a speed signal configured, the box refuses start, ignition-on and ignition-type CAN actions while the car moves | Needs `CAN_SPEED` / `can.speed` |
| Raw frames and DBC signal sends need `confirm=true` from the person | On |

**Never put brake, steering, throttle, airbag or transmission IDs on the allow-list.** Sending to those modules while driving can kill people. The allow-list is for body functions you've verified: locks, windows, lights, horn. If a frame does nothing you expected, stop. Don't experiment with "similar" IDs while the car is running.

## Finding your car's frames

### Use a DBC if one exists

[opendbc](https://github.com/commaai/opendbc) has DBC files for hundreds of cars. Set `can.dbc: path/to/your_car.dbc`. Then `can_decode` shows signals by name (`VehicleSpeed`, `DoorsLocked`...), and `can_send_signal` builds frames from names instead of hex. The DBC also tells you the speed signal's ID, byte, scale and byte order for `CAN_SPEED`.

### Or find them yourself (any AI can walk you through this)

1. Turn transmit off (it's off by default), ignition on, sit in the car.
2. Ask the AI to **record a baseline** while you touch nothing (`can_record_baseline`, 5–10 s).
3. Ask it to **find changes** (`can_find_changes`) and press the lock button 3–4 times during those seconds.
4. It lists the IDs and bytes that took values never seen in the baseline. Rolling counters and noisy sensors are filtered out.
5. Repeat with the button not pressed, to rule out coincidences.

What you usually find first is a **status** frame, the body module reporting "doors locked". The **command** is often a different ID: the switch or key fob receiver asking for a lock. To find it, tap closer to the switch, or look for an ID that only appears while you press the button (`new_id: true`).

### Then make it an action

In `firmware/aac_esp32/config.h` for the box:

```cpp
static const CanAction CAN_ACTIONS[] = {
  //name          role         id     ext    len data                      repeat  ms
  {"can_lock",    ROLE_LOCK,   0x2A0, false, 1, {0x01},                   3,      20},
  {"can_unlock",  ROLE_UNLOCK, 0x2A0, false, 1, {0x02},                   3,      20},
};
static const int CAN_ACTION_COUNT = 2;
#define CAN_TX_ENABLED true
```

Or in `aac.yaml` for python-can:

```yaml
can:
  tx_enabled: true
  actions:
    can_lock:   {role: lock,   id: "0x2A0", data: "01", repeat: 3, interval_ms: 20}
    can_unlock: {role: unlock, id: "0x2A0", data: "02", repeat: 3, interval_ms: 20}
    can_lights_on:  {role: lights, id: "0x2A6", data: "01"}
    can_lights_off: {role: lights, id: "0x2A6", data: "00"}
```

A role ties an action to the everyday tools. With no lock relay wired, `lock_doors` sends the `lock`-role CAN action. On/off tools (`headlights`, `wipers`) use the actions whose names end in `_on` and `_off`.

Many cars check a rolling counter and checksum in each command frame and ignore frames that don't match. A fixed byte string can't do that, so if a replayed frame does nothing, that's the likely reason. The relay approach still works on those cars.

## Try it on the simulator

```sh
python -m aac.cli --sim can            # bus status, actions
python -m aac.cli --sim can-capture 2  # 2 s of traffic, by ID
python -m aac.cli --sim vin            # OBD-II over CAN
python -m aac.cli --sim obd 010C       # raw OBD request
python -m aac.server --sim             # every tool, for your AI
```
