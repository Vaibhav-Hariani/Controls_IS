"""Spawn multiprocessing runners and connect them with Python object pipes."""

from __future__ import annotations

from multiprocessing import Pipe, Process

from src.control_node import run_control_node
from src.traxxas_input_node import run_traxxas_input_node
from src.vesc_node import run_vesc_node


def main() -> int:
    input_reader, input_writer = Pipe(duplex=False)
    target_reader, target_writer = Pipe(duplex=False)

    pipes = [input_reader, input_writer, target_reader, target_writer]

    processes = [
        Process(name="input", target=run_traxxas_input_node, args=(input_writer,)),
        Process(name="control-algo", target=run_control_node, args=(input_reader, target_writer)),
        Process(name="vesc-node", target=run_vesc_node, args=(target_reader,)),
    ]

    for process in processes:
        process.start()

    for pipe in pipes:
        pipe.close()  # Close unused ends in the parent process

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
