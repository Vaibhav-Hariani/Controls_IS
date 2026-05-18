"""Spawn multiprocessing runners and connect them with Python object pipes.

Data flow:
  traxxas_input_node  --[traxxas_pipe]-->
  mice_node           --[mice_pipe]---->  control_node --[target_pipe]--> vesc_node
  vesc_node           <--[imu_pipe]----                 <----------------/
"""

from __future__ import annotations

from multiprocessing import Pipe, Process

from src.control_node import run_control_node
from src.mice_node import run_mice_node
from src.traxxas_input_node import run_traxxas_input_node
from src.vesc_node import run_vesc_node


def main() -> int:
    traxxas_reader, traxxas_writer = Pipe(duplex=False)
    mice_reader,    mice_writer    = Pipe(duplex=False)
    imu_reader,     imu_writer     = Pipe(duplex=False)
    target_reader,  target_writer  = Pipe(duplex=False)

    all_pipes = [
        traxxas_reader, traxxas_writer,
        mice_reader,    mice_writer,
        imu_reader,     imu_writer,
        target_reader,  target_writer,
    ]

    processes = [
        Process(name="traxxas-input", target=run_traxxas_input_node, args=(traxxas_writer,)),
        Process(name="mice-input",    target=run_mice_node,           args=(mice_writer,)),
        Process(name="control-algo",  target=run_control_node,
                args=(traxxas_reader, mice_reader, imu_reader, target_writer)),
        Process(name="vesc-node",     target=run_vesc_node,           args=(target_reader, imu_writer)),
    ]

    for process in processes:
        process.start()

    for pipe in all_pipes:
        pipe.close()  # close unused ends in the parent process

    try:
        for process in processes:
            process.join()
    finally:
        for process in processes:
            if process.is_alive():
                process.terminate()
        for process in processes:
            process.join(timeout=2)

    for process in processes:
        if process.exitcode:
            return process.exitcode
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
