"""Serial helpers for the VESC node."""

from __future__ import annotations

import sys


class DryRunSerial:
    def __init__(self, port: str, baudrate: int):
        self.port = port
        self.baudrate = baudrate

    def __enter__(self):
        print(
            f"DRY_RUN_VESC enabled; not opening {self.port} at {self.baudrate} baud",
            file=sys.stderr,
            flush=True,
        )
        return self

    def __exit__(self, exc_type, exc, traceback):
        return False

    def write(self, packet: bytes) -> int:
        print(f"dry-run packet: {packet.hex(' ')}", file=sys.stderr, flush=True)
        return len(packet)

    def read(self, size: int = 1) -> bytes:
        return b""

    def flush(self) -> None:
        return None


def open_serial(port: str, baudrate: int, dry_run: bool = False):
    if dry_run:
        return DryRunSerial(port, baudrate)

    import serial

    return serial.Serial(port, baudrate=baudrate, timeout=0.1)
