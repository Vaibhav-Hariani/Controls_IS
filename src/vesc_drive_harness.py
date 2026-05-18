"""Steering servo + force (current) commands over VESC UART."""

import math
import time
from dataclasses import dataclass

import pyvesc

from src import globals as config
from src.globals import clamp


# ---------------------------------------------------------------------------
# Calibration
# ---------------------------------------------------------------------------

@dataclass(frozen=True)
class SteeringCalibration:
    min_angle_deg: float = config.MIN_ANGLE_DEG
    center_angle_deg: float = config.CENTER_ANGLE_DEG
    max_angle_deg: float = config.MAX_ANGLE_DEG
    min_servo_pos: float = config.MIN_SERVO_POS
    center_servo_pos: float = config.CENTER_SERVO_POS
    max_servo_pos: float = config.MAX_SERVO_POS

    def angle_to_servo_pos(self, angle_deg: float) -> float:
        if angle_deg <= self.center_angle_deg:
            return _interp_clamped(
                angle_deg,
                self.min_angle_deg,
                self.center_angle_deg,
                self.min_servo_pos,
                self.center_servo_pos,
            )
        return _interp_clamped(
            angle_deg,
            self.center_angle_deg,
            self.max_angle_deg,
            self.center_servo_pos,
            self.max_servo_pos,
        )


@dataclass(frozen=True)
class VelocityCalibration:
    """Retained for diagnostics / legacy callers. Not used in the main pipeline."""

    wheel_diameter_m: float = config.WHEEL_DIAMETER_M
    gear_ratio: float = config.GEAR_RATIO
    motor_pole_pairs: int = config.MOTOR_POLE_PAIRS
    max_erpm: int = config.MAX_ERPM

    def velocity_to_erpm(self, velocity_mps: float) -> int:
        if self.wheel_diameter_m <= 0:
            raise ValueError("wheel_diameter_m must be positive")
        if self.gear_ratio <= 0:
            raise ValueError("gear_ratio must be positive")
        if self.motor_pole_pairs <= 0:
            raise ValueError("motor_pole_pairs must be positive")
        if self.max_erpm <= 0:
            raise ValueError("max_erpm must be positive")

        wheel_rpm = velocity_mps / (math.pi * self.wheel_diameter_m) * 60.0
        erpm = round(wheel_rpm * self.gear_ratio * self.motor_pole_pairs)
        return int(clamp(erpm, -self.max_erpm, self.max_erpm))


@dataclass(frozen=True)
class ForceCalibration:
    """Converts wheel contact force (N) to motor current (A).

    Physical chain:
        wheel_torque  = force_n  * wheel_radius
        motor_torque  = wheel_torque / gear_ratio
        motor_current = motor_torque / Kt
    """

    wheel_radius_m: float = config.WHEEL_DIAMETER_M / 2.0
    gear_ratio: float = config.GEAR_RATIO
    torque_constant_nm_per_a: float = config.MOTOR_TORQUE_CONSTANT_NM_PER_A
    max_current_a: float = config.MAX_CURRENT_A

    def force_to_current(self, force_n: float) -> float:
        """Return motor current in Amps (positive = forward, negative = brake/reverse)."""
        if self.wheel_radius_m <= 0:
            raise ValueError("wheel_radius_m must be positive")
        if self.gear_ratio <= 0:
            raise ValueError("gear_ratio must be positive")
        if self.torque_constant_nm_per_a <= 0:
            raise ValueError("torque_constant_nm_per_a must be positive")
        if self.max_current_a <= 0:
            raise ValueError("max_current_a must be positive")

        wheel_torque_nm = force_n * self.wheel_radius_m
        motor_torque_nm = wheel_torque_nm / self.gear_ratio
        current_a = motor_torque_nm / self.torque_constant_nm_per_a
        return clamp(current_a, -self.max_current_a, self.max_current_a)


# ---------------------------------------------------------------------------
# VESC message types
# ---------------------------------------------------------------------------

class SetServoPosition(metaclass=pyvesc.VESCMessage):
    """Set servo output position; value range is [0.0, 1.0]."""

    id = 12
    fields = [("servo_pos", "h", 1000)]


# ---------------------------------------------------------------------------
# Packet building
# ---------------------------------------------------------------------------

def build_packets(steering_angle_deg: float, force_n: float) -> list[bytes]:
    """Build servo + current packets from a steering angle (deg) and wheel force (N)."""
    servo_pos = SteeringCalibration().angle_to_servo_pos(steering_angle_deg)
    current_a = ForceCalibration().force_to_current(force_n)
    current_ma = int(round(current_a * 1000))  # pyvesc.SetCurrent expects milliamps
    return [
        pyvesc.encode(SetServoPosition(servo_pos)),
        pyvesc.encode(pyvesc.SetCurrent(current_ma)),
    ]


# ---------------------------------------------------------------------------
# Serial helpers
# ---------------------------------------------------------------------------

def _interp_clamped(
    value: float,
    in_min: float,
    in_max: float,
    out_min: float,
    out_max: float,
) -> float:
    if in_min == in_max:
        raise ValueError("input calibration points must be distinct")
    t = clamp((value - in_min) / (in_max - in_min), 0.0, 1.0)
    return out_min + t * (out_max - out_min)


def write_packets(serial_port, packets: list[bytes], write_delay_s: float = config.WRITE_DELAY_S) -> None:
    for packet in packets:
        serial_port.write(packet)
        serial_port.flush()
        if write_delay_s > 0:
            time.sleep(write_delay_s)


def send_packets(port: str, baudrate: int, packets: list[bytes], write_delay_s: float = config.WRITE_DELAY_S) -> None:
    import serial

    with serial.Serial(port, baudrate=baudrate, timeout=0.1) as ser:
        write_packets(ser, packets, write_delay_s)
