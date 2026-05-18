"""Traxxas RC receiver input node for Raspberry Pi GPIO PWM channels."""

from __future__ import annotations

import sys
import time

from src import globals as config
from src.globals import clamp


def main() -> int:
    print("Run this node through pipeline_harness.py so it receives a pipe.")
    return 0


def run_traxxas_input_node(output_pipe) -> None:
    import pigpio

    pi = pigpio.pi()

    steering_reader = PulseWidthReader(pi, config.RECEIVER_STEERING_PIN, pigpio)
    throttle_reader = PulseWidthReader(pi, config.RECEIVER_THROTTLE_PIN, pigpio)
    publish_period_s = 1.0 / config.RECEIVER_PUBLISH_HZ

    print(
        "Traxxas input node ready: "
        f"steering GPIO {config.RECEIVER_STEERING_PIN}, "
        f"throttle GPIO {config.RECEIVER_THROTTLE_PIN}",
        file=sys.stderr,
        flush=True,
    )

    try:
        while True:
            steering_pulse_us = steering_reader.pulse_width_us()
            throttle_pulse_us = throttle_reader.pulse_width_us()

            if steering_pulse_us is not None and throttle_pulse_us is not None:
                angle_deg = steering_pulse_to_angle(steering_pulse_us)
                velocity_mps = throttle_pulse_to_velocity(throttle_pulse_us)
                message = {
                    "timestamp_s": time.time(),
                    "steering_angle_deg": angle_deg,
                    "velocity_mps": velocity_mps,
                    "steering_pulse_us": steering_pulse_us,
                    "throttle_pulse_us": throttle_pulse_us,
                    "quit": False,
                }
                output_pipe.send(message)
                print(
                    f"rx steering={angle_deg:6.2f} deg ({steering_pulse_us:4d} us) "
                    f"velocity={velocity_mps:6.2f} m/s ({throttle_pulse_us:4d} us)",
                    file=sys.stderr,
                    flush=True,
                )
            else:
                message = {
                    "timestamp_s": time.time(),
                    "steering_angle_deg": config.CENTER_ANGLE_DEG,
                    "velocity_mps": 0.0,
                    "steering_pulse_us": steering_pulse_us,
                    "throttle_pulse_us": throttle_pulse_us,
                    "receiver_signal_lost": True,
                    "quit": False,
                }
                output_pipe.send(message)
                print(
                    "rx signal lost: commanding centered steering and zero velocity",
                    file=sys.stderr,
                    flush=True,
                )

            time.sleep(publish_period_s)
    finally:
        steering_reader.close()
        throttle_reader.close()
        pi.stop()
        output_pipe.close()


class PulseWidthReader:
    def __init__(self, pi, pin: int, pigpio_module):
        self.pi = pi
        self.pin = pin
        self.pigpio = pigpio_module
        self._rise_tick = None
        self._pulse_width_us = None
        self._last_update_s = 0.0

        self.pi.set_mode(self.pin, self.pigpio.INPUT)
        self.pi.set_pull_up_down(self.pin, self.pigpio.PUD_DOWN)
        self.pi.set_watchdog(self.pin, int(config.RECEIVER_SIGNAL_TIMEOUT_S * 1000))
        self._callback = self.pi.callback(self.pin, self.pigpio.EITHER_EDGE, self._on_edge)

    def pulse_width_us(self) -> int | None:
        if time.time() - self._last_update_s > config.RECEIVER_SIGNAL_TIMEOUT_S:
            return None
        return self._pulse_width_us

    def close(self) -> None:
        self._callback.cancel()
        self.pi.set_watchdog(self.pin, 0)

    def _on_edge(self, gpio: int, level: int, tick: int) -> None:
        if level == 1:
            self._rise_tick = tick
        elif level == 0 and self._rise_tick is not None:
            self._pulse_width_us = self.pigpio.tickDiff(self._rise_tick, tick)
            self._last_update_s = time.time()
        elif level == 2:
            self._pulse_width_us = None


def steering_pulse_to_angle(pulse_us: int) -> float:
    centered = _apply_deadband(pulse_us)
    return _piecewise_map(
        centered,
        config.RECEIVER_MIN_PULSE_US,
        config.RECEIVER_CENTER_PULSE_US,
        config.RECEIVER_MAX_PULSE_US,
        config.MIN_ANGLE_DEG,
        config.CENTER_ANGLE_DEG,
        config.MAX_ANGLE_DEG,
    )


def throttle_pulse_to_velocity(pulse_us: int) -> float:
    centered = _apply_deadband(pulse_us)
    return _piecewise_map(
        centered,
        config.RECEIVER_MIN_PULSE_US,
        config.RECEIVER_CENTER_PULSE_US,
        config.RECEIVER_MAX_PULSE_US,
        -config.RECEIVER_MAX_REVERSE_VELOCITY_MPS,
        0.0,
        config.RECEIVER_MAX_FORWARD_VELOCITY_MPS,
    )


def _apply_deadband(pulse_us: int) -> int:
    if abs(pulse_us - config.RECEIVER_CENTER_PULSE_US) <= config.RECEIVER_DEADBAND_US:
        return config.RECEIVER_CENTER_PULSE_US
    return pulse_us


def _piecewise_map(
    value: int,
    in_min: int,
    in_center: int,
    in_max: int,
    out_min: float,
    out_center: float,
    out_max: float,
) -> float:
    if value <= in_center:
        value = clamp(value, in_min, in_center)
        ratio = (value - in_min) / (in_center - in_min)
        return out_min + ratio * (out_center - out_min)

    value = clamp(value, in_center, in_max)
    ratio = (value - in_center) / (in_max - in_center)
    return out_center + ratio * (out_max - out_center)
