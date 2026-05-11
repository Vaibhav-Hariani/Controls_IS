"""Control algorithm runner.

This is a pass-through until the black-box controller is wired in.
"""

from __future__ import annotations

import sys


def main() -> int:
    print("Run this node through pipeline_harness.py so it receives pipes.")
    return 0


def run_control_node(input_pipe, output_pipe) -> None:
    print("Control node ready", file=sys.stderr, flush=True)

    while True:
        user_input = input_pipe.recv()
        output_pipe.send(user_input)
        if user_input.get("quit"):
            break

    input_pipe.close()
    output_pipe.close()


if __name__ == "__main__":
    raise SystemExit(main())
