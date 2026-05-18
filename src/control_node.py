"""Control algorithm runner.

Receives inputs from three sources via multiprocessing Connections:
  traxxas_pipe — steering angle + velocity from the RC receiver (triggers output)
  mice_pipe    — dual optical mouse delta/cumulative data
  imu_pipe     — VESC IMU (roll/pitch/yaw, accel, gyro)

On every traxxas message the node publishes the current fused state to output_pipe.
Mouse and IMU messages update the stored state but do not trigger output on their own.

This is a pass-through until the black-box controller is wired in.
"""

from __future__ import annotations

import sys
from multiprocessing.connection import wait

from src import globals as config


def main() -> int:
    print("Run this node through pipeline_harness.py so it receives pipes.")
    return 0


def run_control_node(traxxas_pipe, mice_pipe, imu_pipe, output_pipe) -> None:
    print("Control node ready", file=sys.stderr, flush=True)

    state: dict = {
        "steering_angle_deg": config.CENTER_ANGLE_DEG,
        "velocity_mps": 0.0,   # setpoint from traxxas / keyboard
        "force_n": 0.0,         # actuator command sent to vesc_node
        "mouse0": {"delta_x": 0, "delta_y": 0, "cumulative_x": 0, "cumulative_y": 0},
        "mouse1": {"delta_x": 0, "delta_y": 0, "cumulative_x": 0, "cumulative_y": 0},
        "imu": None,
        "quit": False,
    }

    source_map = {
        id(traxxas_pipe): "traxxas",
        id(mice_pipe):    "mice",
        id(imu_pipe):     "imu",
    }
    inputs = [traxxas_pipe, mice_pipe, imu_pipe]

    while True:
        ready = wait(inputs)
        for conn in ready:
            msg = conn.recv()
            src = source_map[id(conn)]

            if src == "traxxas":
                state.update(msg)
                # TODO: replace with real closed-loop controller
                state["force_n"] = state["velocity_mps"] * config.OPEN_LOOP_FORCE_GAIN_N_PER_MPS
                output_pipe.send(state.copy())
                if msg.get("quit"):
                    output_pipe.close()
                    traxxas_pipe.close()
                    mice_pipe.close()
                    imu_pipe.close()
                    return

            elif src == "mice":
                state["mouse0"] = msg["mouse0"]
                state["mouse1"] = msg["mouse1"]

            elif src == "imu":
                state["imu"] = msg


if __name__ == "__main__":
    raise SystemExit(main())
