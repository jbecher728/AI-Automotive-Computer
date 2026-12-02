## OBD-II over CAN

1. Connect the transceiver's CANH/CANL to the OBD-II port: **pin 6 = CAN high, pin 14 = CAN low**. Don't add a terminator; the car has its own.
2. OBD-II needs the box to send requests. The builder turns on `CAN_TX_ENABLED` with OBD only: no raw frames, no actions.
3. **Check it:** `python -m aac.cli vin`, then `python -m aac.cli engine` with the key on.
