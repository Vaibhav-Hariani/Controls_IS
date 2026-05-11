"""Keyboard input node that publishes Python objects to a pipe."""

from __future__ import annotations

import select
import sys
import termios
import time
import tty

from src import globals as config
from src.vesc_drive_harness import clamp_value


def run_keyboard_node(output_pipe) -> None:
    angle_deg = config.START_ANGLE_DEG
    velocity_mps = config.START_VELOCITY_MPS

    print(
        "Keyboard input node: arrows update command, space stops, q quits",
        file=sys.stderr,
        flush=True,
    )
    _publish(output_pipe, angle_deg, velocity_mps)

    with open("/dev/tty", "r") as input_stream:
        old_settings = termios.tcgetattr(input_stream)
        try:
            tty.setcbreak(input_stream.fileno())
            while True:
                key = _read_key(input_stream)
                if key is None:
                    continue
                if key == "q":
                    _publish(output_pipe, config.CENTER_ANGLE_DEG, 0.0, quit_requested=True)
                    break
                if key == " ":
                    angle_deg = config.CENTER_ANGLE_DEG
                    velocity_mps = 0.0
                elif key == "\x1b[A":
                    velocity_mps += config.VELOCITY_STEP_MPS
                elif key == "\x1b[B":
                    velocity_mps -= config.VELOCITY_STEP_MPS
                elif key == "\x1b[D":
                    angle_deg -= config.ANGLE_STEP_DEG
                elif key == "\x1b[C":
                    angle_deg += config.ANGLE_STEP_DEG
                else:
                    continue

                angle_deg = clamp_value(angle_deg, config.MIN_ANGLE_DEG, config.MAX_ANGLE_DEG)
                _publish(output_pipe, angle_deg, velocity_mps)
        finally:
            termios.tcsetattr(input_stream, termios.TCSADRAIN, old_settings)
            output_pipe.close()


def _read_key(input_stream) -> str | None:
    ready, _, _ = select.select([input_stream], [], [], 0.1)
    if not ready:
        return None

    first = input_stream.read(1)
    if first != "\x1b":
        return first

    ready, _, _ = select.select([input_stream], [], [], 0.01)
    if not ready:
        return first
    second = input_stream.read(1)

    ready, _, _ = select.select([input_stream], [], [], 0.01)
    if not ready:
        return first + second
    third = input_stream.read(1)
    return first + second + third


def _publish(output_pipe, angle_deg: float, velocity_mps: float, quit_requested: bool = False) -> None:
    message = {
        "timestamp_s": time.time(),
        "steering_angle_deg": angle_deg,
        "velocity_mps": velocity_mps,
        "quit": quit_requested,
    }
    output_pipe.send(message)
    print(
        f"input steering={angle_deg:6.2f} deg velocity={velocity_mps:6.2f} m/s",
        file=sys.stderr,
        flush=True,
    )
