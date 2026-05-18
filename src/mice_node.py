"""Dual optical mouse sensor node (USB HID / evdev).

Discovers two mice automatically (or uses configured device paths), runs one
reader thread per device to accumulate relative motion events, and publishes
a snapshot message at MOUSE_PUBLISH_HZ.

Published message schema:
  {
    "timestamp_s": float,
    "mouse0": {"delta_x": int, "delta_y": int, "cumulative_x": int, "cumulative_y": int},
    "mouse1": {"delta_x": int, "delta_y": int, "cumulative_x": int, "cumulative_y": int},
  }

delta_* resets to zero after each publish.  cumulative_* never resets.
"""

from __future__ import annotations

import sys
import threading
import time

from src import globals as config


def main() -> int:
    print("Run this node through pipeline_harness.py so it receives a pipe.")
    return 0


def run_mice_node(output_pipe, mouse0_path: str = "", mouse1_path: str = "") -> None:
    import evdev
    from evdev import ecodes

    path0 = mouse0_path or config.MOUSE_0_DEVICE
    path1 = mouse1_path or config.MOUSE_1_DEVICE

    if not path0 or not path1:
        found = _find_mice(evdev)
        if len(found) < 2:
            print(
                f"mice_node: found {len(found)} mouse device(s), need 2 — "
                "set MOUSE_0_DEVICE / MOUSE_1_DEVICE in globals.py",
                file=sys.stderr,
                flush=True,
            )
            output_pipe.close()
            return
        path0 = path0 or found[0]
        path1 = path1 or found[1]

    dev0 = evdev.InputDevice(path0)
    dev1 = evdev.InputDevice(path1)
    print(
        f"mice_node: mouse0={dev0.name!r} ({path0}), mouse1={dev1.name!r} ({path1})",
        file=sys.stderr,
        flush=True,
    )

    # Shared state: [mouse0, mouse1]
    delta      = [{"x": 0, "y": 0}, {"x": 0, "y": 0}]
    cumulative = [{"x": 0, "y": 0}, {"x": 0, "y": 0}]
    locks      = [threading.Lock(), threading.Lock()]
    stop       = threading.Event()

    def _reader(dev, idx: int) -> None:
        for event in dev.read_loop():
            if stop.is_set():
                return
            if event.type == ecodes.EV_REL:
                with locks[idx]:
                    if event.code == ecodes.REL_X:
                        delta[idx]["x"]      += event.value
                        cumulative[idx]["x"] += event.value
                    elif event.code == ecodes.REL_Y:
                        delta[idx]["y"]      += event.value
                        cumulative[idx]["y"] += event.value

    threads = [
        threading.Thread(target=_reader, args=(dev0, 0), daemon=True),
        threading.Thread(target=_reader, args=(dev1, 1), daemon=True),
    ]
    for t in threads:
        t.start()

    publish_period_s = 1.0 / config.MOUSE_PUBLISH_HZ

    try:
        while True:
            time.sleep(publish_period_s)

            snapshots = []
            for idx in range(2):
                with locks[idx]:
                    dx, dy = delta[idx]["x"],      delta[idx]["y"]
                    cx, cy = cumulative[idx]["x"], cumulative[idx]["y"]
                    delta[idx]["x"] = 0
                    delta[idx]["y"] = 0
                snapshots.append({"delta_x": dx, "delta_y": dy, "cumulative_x": cx, "cumulative_y": cy})

            output_pipe.send({
                "timestamp_s": time.time(),
                "mouse0": snapshots[0],
                "mouse1": snapshots[1],
            })
    finally:
        stop.set()
        dev0.close()
        dev1.close()
        output_pipe.close()


def _find_mice(evdev) -> list[str]:
    """Return paths of devices that report relative axes (mice), up to 2."""
    from evdev import ecodes
    mice: list[str] = []
    for path in sorted(evdev.list_devices()):
        try:
            dev = evdev.InputDevice(path)
            has_rel = ecodes.EV_REL in dev.capabilities()
            dev.close()
        except Exception:
            continue
        if has_rel:
            mice.append(path)
            if len(mice) == 2:
                break
    return mice


if __name__ == "__main__":
    raise SystemExit(main())
