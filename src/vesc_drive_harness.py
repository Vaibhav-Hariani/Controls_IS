"""Small command-line harness for steering servo + velocity commands over VESC UART."""

import math
import time
from dataclasses import dataclass

import pyvesc

from src import globals as config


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
        return int(_clamp(erpm, -self.max_erpm, self.max_erpm))


def _clamp(value: float, lower: float, upper: float) -> float:
    return max(lower, min(value, upper))


def clamp_value(value: float, lower: float, upper: float) -> float:
    return _clamp(value, lower, upper)


def _interp_clamped(
    value: float,
    in_min: float,
    in_max: float,
    out_min: float,
    out_max: float,
) -> float:
    if in_min == in_max:
        raise ValueError("input calibration points must be distinct")
    t = _clamp((value - in_min) / (in_max - in_min), 0.0, 1.0)
    return out_min + t * (out_max - out_min)


def build_packets(steering_angle_deg: float, velocity_mps: float) -> list[bytes]:
    steering = SteeringCalibration()
    velocity = VelocityCalibration()

    servo_pos = steering.angle_to_servo_pos(steering_angle_deg)
    erpm = velocity.velocity_to_erpm(velocity_mps)

    return [
        pyvesc.encode(SetServoPosition(servo_pos)),
        pyvesc.encode(pyvesc.SetRPM(erpm)),
    ]


class SetServoPosition(metaclass=pyvesc.VESCMessage):
    """Set servo output position; value range is [0.0, 1.0]."""

    id = 12
    fields = [
        ("servo_pos", "h", 1000),
    ]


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
