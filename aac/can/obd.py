"""OBD-II over CAN (SAE J1979): request bytes, answer decoding, trouble codes, VIN."""

from __future__ import annotations

# PID -> (name, unit, decoder(A, B, C, D)). Formulas are SAE J1979.
PIDS = {
    0x04: ("engine_load_pct", "%", lambda a, b, c, d: round(a * 100 / 255, 1)),
    0x05: ("coolant_f", "°F", lambda a, b, c, d: round((a - 40) * 9 / 5 + 32)),
    0x06: ("short_fuel_trim_pct", "%", lambda a, b, c, d: round(a * 100 / 128 - 100, 1)),
    0x07: ("long_fuel_trim_pct", "%", lambda a, b, c, d: round(a * 100 / 128 - 100, 1)),
    0x0B: ("map_kpa", "kPa", lambda a, b, c, d: a),
    0x0C: ("rpm", "rpm", lambda a, b, c, d: round((a * 256 + b) / 4)),
    0x0D: ("speed_mph", "mph", lambda a, b, c, d: round(a * 0.621371, 1)),
    0x0E: ("timing_advance_deg", "deg", lambda a, b, c, d: a / 2 - 64),
    0x0F: ("intake_air_f", "°F", lambda a, b, c, d: round((a - 40) * 9 / 5 + 32)),
    0x10: ("maf_gps", "g/s", lambda a, b, c, d: round((a * 256 + b) / 100, 2)),
    0x11: ("throttle_pct", "%", lambda a, b, c, d: round(a * 100 / 255, 1)),
    0x1F: ("run_time_s", "s", lambda a, b, c, d: a * 256 + b),
    0x2F: ("fuel_level_pct", "%", lambda a, b, c, d: round(a * 100 / 255, 1)),
    0x33: ("baro_kpa", "kPa", lambda a, b, c, d: a),
    0x42: ("battery_v", "V", lambda a, b, c, d: round((a * 256 + b) / 1000, 2)),
    0x46: ("ambient_f", "°F", lambda a, b, c, d: round((a - 40) * 9 / 5 + 32)),
    0x5C: ("oil_temp_f", "°F", lambda a, b, c, d: round((a - 40) * 9 / 5 + 32)),
}
NAME_TO_PID = {v[0]: k for k, v in PIDS.items()}


class ObdError(Exception):
    pass


def decode_pid(pid: int, payload: bytes):
    """payload = the answer after the 41 <pid> header."""
    if pid not in PIDS:
        return None
    name, unit, fn = PIDS[pid]
    b = list(payload) + [0, 0, 0, 0]
    return {"name": name, "value": fn(*b[:4]), "unit": unit}


def check_answer(service: int, answer: bytes, pid: int | None = None) -> bytes:
    """Strip and verify the positive-response header; raise on a negative answer."""
    if not answer:
        raise ObdError("empty answer")
    if answer[0] == 0x7F:
        code = answer[2] if len(answer) > 2 else 0
        raise ObdError(f"the ECU refused the request (negative response 0x{code:02X})")
    if answer[0] != service + 0x40:
        raise ObdError(f"unexpected answer {answer.hex().upper()}")
    if pid is not None:
        if len(answer) < 2 or answer[1] != pid:
            raise ObdError(f"answer for a different PID: {answer.hex().upper()}")
        return answer[2:]
    return answer[1:]


def dtc_text(hi: int, lo: int) -> str:
    return "PCBU"[hi >> 6] + f"{(hi >> 4) & 3}{hi & 0xF:X}{lo:02X}"


def decode_dtcs(service: int, answer: bytes) -> list[str]:
    """Service 03/07/0A answer -> ["P0301", ...]. CAN answers start with a count byte."""
    body = check_answer(service, answer)
    if len(body) % 2 == 1:  # count byte first on CAN
        body = body[1:]
    codes = []
    for i in range(0, len(body) - 1, 2):
        if body[i] or body[i + 1]:
            codes.append(dtc_text(body[i], body[i + 1]))
    return codes


def decode_vin(answer: bytes) -> str:
    body = check_answer(0x09, answer, 0x02)
    if body and body[0] == 0x01:  # number-of-data-items byte
        body = body[1:]
    return bytes(b for b in body if 32 < b < 127).decode("ascii")


def decode_supported(base: int, payload: bytes) -> list[int]:
    """PID 00/20/40/... bitmask -> list of supported PIDs."""
    bits = int.from_bytes(bytes(payload[:4]).ljust(4, b"\0"), "big")
    return [base + i + 1 for i in range(32) if bits & (1 << (31 - i))]


# A short list of what the common P-codes mean, so the AI has something to start from.
DTC_HINTS = {
    "P0171": "System too lean (bank 1)", "P0172": "System too rich (bank 1)",
    "P0174": "System too lean (bank 2)", "P0300": "Random/multiple cylinder misfire",
    "P0301": "Cylinder 1 misfire", "P0302": "Cylinder 2 misfire", "P0303": "Cylinder 3 misfire",
    "P0304": "Cylinder 4 misfire", "P0401": "EGR flow insufficient",
    "P0420": "Catalyst efficiency below threshold (bank 1)", "P0430": "Catalyst efficiency below threshold (bank 2)",
    "P0440": "EVAP system malfunction", "P0442": "EVAP small leak", "P0455": "EVAP large leak",
    "P0456": "EVAP very small leak", "P0128": "Coolant below thermostat temperature",
    "P0135": "O2 sensor heater (bank 1 sensor 1)", "P0500": "Vehicle speed sensor",
    "P0562": "System voltage low", "P0700": "Transmission control system fault",
}
