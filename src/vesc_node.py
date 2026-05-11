"""VESC process node.

Reads target objects from a pipe and sends corresponding packets to the VESC.
"""

from __future__ import annotations

import sys

from src import vesc_serial
from src import globals as config
from src.vesc_drive_harness import SteeringCalibration, VelocityCalibration, build_packets, write_packets


def main() -> int:
    print("Run this node through pipeline_harness.py so it receives a pipe.")
    return 0


def run_vesc_node(input_pipe) -> None:
    print("VESC node ready", file=sys.stderr, flush=True)

    with vesc_serial.open_serial(config.PORT, config.BAUDRATE, config.DRY_RUN_VESC) as ser:
        while True:
            target = input_pipe.recv()
            angle_deg = float(target["steering_angle_deg"])
            velocity_mps = float(target["velocity_mps"])

            write_packets(ser, build_packets(angle_deg, velocity_mps))
            erpm = VelocityCalibration().velocity_to_erpm(velocity_mps)
            servo_pos = SteeringCalibration().angle_to_servo_pos(angle_deg)
            print(
                f"vesc steering={angle_deg:6.2f} deg servo={servo_pos:.3f} "
                f"velocity={velocity_mps:6.2f} m/s erpm={erpm:6d}",
                file=sys.stderr,
                flush=True,
            )

            if target.get("quit"):
                break

        write_packets(ser, build_packets(config.CENTER_ANGLE_DEG, 0.0))
        print("VESC node stopped: centered steering and zero velocity sent", file=sys.stderr, flush=True)

    input_pipe.close()


if __name__ == "__main__":
    raise SystemExit(main())
