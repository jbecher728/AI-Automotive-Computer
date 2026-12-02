# Safety

This project lets software switch real circuits in a vehicle. Read this before you connect anything.

## Where each rule lives

| Rule | Enforced by | Can an AI get around it? |
|---|---|---|
| All relays off at power-up | ESP32 (`setup()`, before Wi-Fi) | No |
| Starter only via the start sequence, max crank time, cooldown | ESP32 (`logic.h`) | No |
| Ignition off if the start fails or the engine stalls | ESP32 | No |
| Remote run timer (15 min default) | ESP32 | Only by calling `extend_run_time`, which is logged |
| Momentary controls always release; partner relays never together | ESP32 | No |
| Inhibit switch blocks everything but "off" | ESP32 + your hidden switch | No |
| API token required | ESP32 | Only with the token |
| Confirmation for start, stop, clear codes | MCP server (`aac/car.py`) | An AI could pass `confirm=true` without asking you. The prompt tells it not to; the audit log shows whether it did |
| No ignition commands while moving | MCP server, using engine data | Only works when an engine adapter reports speed |
| Audit log | MCP server | Not by itself |
| CAN: listen-only by default; sends only named actions, allow-listed raw IDs and read-only OBD-II; rate limit; inhibit blocks sends | ESP32 (`can_logic.h`) | No (on the box backend) |
| No start / ignition-on while CAN speed shows the car moving | ESP32 (`logic.h`, fed by `can_logic.h`) | No, once `CAN_SPEED` is set |
| Raw CAN frames need `confirm=true` | MCP server | Same caveat as the other confirmations |

The ESP32 rules are the ones to rely on. The server-side rules make a well-behaved AI safer, but treat them as guidance.

## Hard rules for the build

1. **Parallel with the key.** The ignition and starter relays must parallel the key switch, never sit in series with it. Then the box can't switch off an engine that someone started with the key and is driving.
2. **Keep the factory neutral-safety switch** in the starter circuit. Don't remote-start a manual-transmission car.
3. **Fuse the box's 12 V feed** (5 A) close to where you tap it.
4. **Use relays for signals; use external automotive relays for loads.**
5. **Never remote-start in an enclosed space** like a garage. Carbon monoxide kills. The run timer limits exposure but doesn't prevent it.
6. **Bench-test the box on a 12 V supply** and click every relay before it goes in the car.
7. **Fit the inhibit switch.** Flip it when the car is at a mechanic's, being driven by someone else, or parked somewhere remote start would be a bad idea.
8. **CAN: never allow-list brake, steering, throttle, airbag or transmission IDs.** Allow-list only body functions you've verified. Leave transmit off until you need it (see [can.md](can.md)).
9. **Keep the token secret.** Anyone with the token, on a network that can reach the box, can unlock your car. Don't expose the ESP32 to the internet directly. Expose the MCP server through an authenticated tunnel instead (see [connect-ai.md](connect-ai.md)).

## Legal

Many places limit how long a vehicle may idle unattended, and some insurers care about aftermarket remote starters. Check yours.
