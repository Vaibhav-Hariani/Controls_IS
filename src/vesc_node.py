"""VESC process node.

Reads target objects from a pipe and sends corresponding packets to the VESC.
Also polls the VESC IMU at VESC_IMU_POLL_HZ and publishes readings on imu_pipe.
Drive commands and IMU requests share the serial port under a threading.Lock.
"""

from __future__ import annotations

import sys
import threading
import time

from src import vesc_serial
from src import globals as config
from src import vesc_imu
from src.vesc_drive_harness import SteeringCalibration, VelocityCalibration, build_packets, write_packets


def main() -> int:
    print("Run this node through pipeline_harness.py so it receives a pipe.")
    return 0


def run_vesc_node(input_pipe, imu_pipe) -> None:
    print("VESC node ready", file=sys.stderr, flush=True)

    with vesc_serial.open_serial(config.PORT, config.BAUDRATE, config.DRY_RUN_VESC) as ser:
        lock = threading.Lock()
        stop_event = threading.Event()
        is_dry_run = isinstance(ser, vesc_serial.DryRunSerial)

        imu_thread = threading.Thread(
            target=_imu_poller,
            args=(ser, imu_pipe, lock, stop_event, is_dry_run),
            daemon=True,
        )
        imu_thread.start()

        try:
            while True:
                target = input_pipe.recv()
                angle_deg    = float(target["steering_angle_deg"])
                velocity_mps = float(target["velocity_mps"])

                with lock:
                    write_packets(ser, build_packets(angle_deg, velocity_mps))

                erpm      = VelocityCalibration().velocity_to_erpm(velocity_mps)
                servo_pos = SteeringCalibration().angle_to_servo_pos(angle_deg)
                print(
                    f"vesc steering={angle_deg:6.2f} deg servo={servo_pos:.3f} "
                    f"velocity={velocity_mps:6.2f} m/s erpm={erpm:6d}",
                    file=sys.stderr,
                    flush=True,
                )

                if target.get("quit"):
                    break
        finally:
            stop_event.set()
            imu_thread.join(timeout=2.0)
            with lock:
                write_packets(ser, build_packets(config.CENTER_ANGLE_DEG, 0.0))
            print("VESC node stopped: centered steering and zero velocity sent", file=sys.stderr, flush=True)

    input_pipe.close()
    imu_pipe.close()


def _imu_poller(ser, imu_pipe, lock: threading.Lock, stop_event: threading.Event, dry_run: bool) -> None:
    interval_s = 1.0 / config.VESC_IMU_POLL_HZ

    while not stop_event.is_set():
        t0 = time.monotonic()

        if dry_run:
            data = _mock_imu()
        else:
            with lock:
                data = vesc_imu.read_imu(ser, config.VESC_IMU_MASK)

        if data is not None:
            try:
                imu_pipe.send(data)
            except BrokenPipeError:
                return

        remaining = interval_s - (time.monotonic() - t0)
        if remaining > 0:
            stop_event.wait(remaining)


def _mock_imu() -> dict:
    return {
        "timestamp_s": time.time(),
        "roll_deg":  0.0,
        "pitch_deg": 0.0,
        "yaw_deg":   0.0,
        "accel_x_g": 0.0,
        "accel_y_g": 0.0,
        "accel_z_g": 1.0,
        "gyro_x_dps": 0.0,
        "gyro_y_dps": 0.0,
        "gyro_z_dps": 0.0,
    }


if __name__ == "__main__":
    raise SystemExit(main())
