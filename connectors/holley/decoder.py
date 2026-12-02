"""Holley EFI (HP, Dominator, Terminator X / X Max, Sniper) in Racepak CAN output mode.

The protocol, as published in the NHRA EFI Specifications and implemented by
github.com/350SBC/AutoDashBackEnd (whose real captures the tests use):

  * 29-bit IDs at 1 Mbit/s.
  * ID bits: 28 command (=1), 27:25 target (=111 broadcast), 24:14 channel index,
    13:11 source (=010, the Holley ECU), 10:0 the low 11 bits of the ECU serial number.
  * Each "monitor" frame carries two values, bytes 0-3 and 4-7, each a signed
    big-endian fixed-point 24.8 number (value * 256).

Holley's native (non-Racepak) bus uses a different, unpublished layout; select
"Racepak" for the CAN output in Holley's software (see SETUP.md).
"""

from __future__ import annotations

import struct

# channel index -> (name of value in bytes 0-3, name of value in bytes 4-7); None = not decoded
CHANNELS = {
    0: (None, "rpm"),                       # bytes 0-3 are a millisecond clock, not 24.8
    1: ("injector_pw_ms", "fuel_flow_lbh"),
    2: ("closed_loop", "injector_duty_pct"),
    3: ("afr_left", "closed_loop_comp_pct"),
    4: ("afr_target", "afr_right"),
    5: ("timing_deg", "afr"),               # "AFR average"
    6: ("map_kpa", "knock_retard_deg"),
    7: ("intake_air_f", "throttle_pct"),
    8: ("baro_kpa", "coolant_f"),
    9: ("oil_pressure_psi", "battery_v"),
    10: ("pedal_pct", "fuel_pressure_psi"),
    18: ("line_pressure_pct", "speed_mph"),
}
BASE = 0x1E001000  # command bit, broadcast target, channel 0, source 010
SERIAL_MASK = 0x7FF
SPEED_CHANNEL = 18


def _channel_id(index: int, serial: int) -> int:
    return (BASE & ~(0x7FF << 14)) | (index << 14) | (serial & SERIAL_MASK)


class Decoder:
    def __init__(self, params: dict | None = None):
        params = params or {}
        s = params.get("serial")
        # Holley prints the serial number in decimal; only its low 11 bits are in the ID.
        self.serial = None if s in (None, "", "any") else int(s) & SERIAL_MASK

    def decode(self, frame) -> dict | None:
        if not frame.ext or len(frame.data) != 8:
            return None
        fid = frame.id
        if (fid >> 25) & 0xF != 0xF or (fid >> 11) & 0x7 != 0x2:
            return None
        if self.serial is not None and fid & SERIAL_MASK != self.serial:
            return None
        names = CHANNELS.get((fid >> 14) & 0x7FF)
        if not names:
            return None
        a, b = struct.unpack(">ii", bytes(frame.data))
        out = {}
        for name, raw in zip(names, (a, b)):
            if name:
                out[name] = round(raw / 256, 3)
        return out

    def encode(self, values: dict) -> list:
        """Frames carrying `values` (for the simulator and self-tests)."""
        from aac.can.core import CanFrame
        serial = self.serial if self.serial is not None else 0x2D0
        frames = []
        for index, names in CHANNELS.items():
            raw = []
            for name in names:
                v = values.get(name, 0) if name else 0
                raw.append(int(round(float(v) * 256)))
            frames.append(CanFrame(_channel_id(index, serial), struct.pack(">ii", *raw), True))
        return frames

    def speed_signal(self) -> dict:
        """For the ESP32's own moving guard (firmware CAN_SPEED)."""
        serial = self.serial if self.serial is not None else 0
        return {"id": _channel_id(SPEED_CHANNEL, serial), "ext": True, "start_byte": 4, "n_bytes": 4,
                "big_endian": True, "scale": 1 / 256, "offset": 0.0, "kph": False,
                "id_mask": 0xFFFFFFFF if self.serial is not None else 0xFFFFF800, "signed": True}
