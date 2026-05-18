"""VESC IMU interface — COMM_GET_IMU_DATA (command 65).

Packet layout (request):
  [0x02, len, 0x41, mask_hi, mask_lo, crc_hi, crc_lo, 0x03]

Response payload (after stripping framing):
  [0x41, mask_hi, mask_lo, <fields per mask>]

Mask bits:
  0x01 — roll / pitch / yaw  (radians, big-endian IEEE 754 float32)
  0x02 — accel x/y/z         (g)
  0x04 — gyro x/y/z          (rad/s → stored as deg/s here)
  0x08 — magnetometer
  0x10 — quaternion
"""

from __future__ import annotations

import math
import struct
import time
from typing import Optional

from PyCRC.CRCCCITT import CRCCCITT

COMM_GET_IMU_DATA = 65

IMU_MASK_RPY  = 0x01
IMU_MASK_ACCEL = 0x02
IMU_MASK_GYRO  = 0x04


# ---------------------------------------------------------------------------
# Public API
# ---------------------------------------------------------------------------

def build_request(mask: int) -> bytes:
    payload = bytes([COMM_GET_IMU_DATA, (mask >> 8) & 0xFF, mask & 0xFF])
    return _pack(payload)


def read_imu(ser, mask: int, timeout_s: float = 0.05) -> Optional[dict]:
    """Send request + read/parse one response. Returns dict or None on error."""
    ser.write(build_request(mask))
    ser.flush()
    payload = _read_packet(ser, timeout_s)
    if payload is None:
        return None
    return _parse(payload, mask)


# ---------------------------------------------------------------------------
# Packet framing
# ---------------------------------------------------------------------------

def _pack(payload: bytes) -> bytes:
    n = len(payload)
    header = bytes([0x02, n]) if n <= 255 else bytes([0x03, (n >> 8) & 0xFF, n & 0xFF])
    crc = CRCCCITT(0).calculate(payload)
    return header + payload + bytes([(crc >> 8) & 0xFF, crc & 0xFF, 0x03])


def _read_packet(ser, timeout_s: float) -> Optional[bytes]:
    deadline = time.monotonic() + timeout_s
    buf = bytearray()
    while time.monotonic() < deadline:
        chunk = ser.read(64)
        if chunk:
            buf.extend(chunk)
        result = _extract(buf)
        if result is not None:
            return result
    return None


def _extract(buf: bytearray) -> Optional[bytes]:
    for i, byte in enumerate(buf):
        if byte == 0x02 and i + 2 < len(buf):
            length = buf[i + 1]
            end = i + 2 + length
            if end + 3 > len(buf):
                break
            payload = bytes(buf[i + 2:end])
            crc_rx = (buf[end] << 8) | buf[end + 1]
            if buf[end + 2] == 0x03 and CRCCCITT(0).calculate(payload) == crc_rx:
                return payload
    return None


# ---------------------------------------------------------------------------
# Payload parsing
# ---------------------------------------------------------------------------

def _parse(payload: bytes, mask: int) -> Optional[dict]:
    # payload[0] = cmd byte, payload[1:3] = echoed mask
    if len(payload) < 3 or payload[0] != COMM_GET_IMU_DATA:
        return None

    result: dict = {"timestamp_s": time.time()}
    pos = 3

    if mask & IMU_MASK_RPY:
        if pos + 12 > len(payload):
            return None
        roll, pitch, yaw = struct.unpack_from(">fff", payload, pos)
        result["roll_deg"]  = math.degrees(roll)
        result["pitch_deg"] = math.degrees(pitch)
        result["yaw_deg"]   = math.degrees(yaw)
        pos += 12

    if mask & IMU_MASK_ACCEL:
        if pos + 12 > len(payload):
            return None
        ax, ay, az = struct.unpack_from(">fff", payload, pos)
        result["accel_x_g"] = ax
        result["accel_y_g"] = ay
        result["accel_z_g"] = az
        pos += 12

    if mask & IMU_MASK_GYRO:
        if pos + 12 > len(payload):
            return None
        gx, gy, gz = struct.unpack_from(">fff", payload, pos)
        result["gyro_x_dps"] = math.degrees(gx)
        result["gyro_y_dps"] = math.degrees(gy)
        result["gyro_z_dps"] = math.degrees(gz)
        pos += 12

    return result
