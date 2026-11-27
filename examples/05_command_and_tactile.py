#!/usr/bin/env python3
"""Step 5: command the fingers and read tactile at the same time with `HandLoop`.
THE HAND MOVES.

    python examples/05_command_and_tactile.py --can can0
    python examples/05_command_and_tactile.py --can can0 --fingers 0,1   # faster thumb/index

The four fingers slowly close and open. `HandLoop` owns the bus: it sends the newest
target, then reads the selected fingertips, round after round. Your code only calls
`set_target()` and `state()`, from any thread, at any rate.
"""

import argparse
import math
import os
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
from l6hand import HandLoop  # noqa: E402
from l6hand.cli import add_hand_args, open_hand  # noqa: E402
from l6hand.protocol import FINGER_NAMES  # noqa: E402

ap = add_hand_args(argparse.ArgumentParser(description=__doc__))
ap.add_argument("--fingers", default="0,1,2,3,4", help="fingertips to read")
ap.add_argument("--seconds", type=float, default=20.0)
a = ap.parse_args()
fingers = [int(f) for f in a.fingers.split(",")]

if not a.sim and input("The hand will move. Continue? [y/N] ").lower() != "y":
    sys.exit()

with open_hand(a) as hand:
    hand.set_speed(120)
    hand.set_torque(120)
    loop = HandLoop(hand, fingers=fingers, position_every=0).start()
    t0 = time.monotonic()
    last_print = 0.0
    while (t := time.monotonic() - t0) < a.seconds:
        bend = int(255 - 115 * (0.5 - 0.5 * math.cos(2 * math.pi * t / 4.0)))  # 255 -> 140 -> 255
        loop.set_target([255, 255, bend, bend, bend, bend])
        if t - last_print > 0.5:
            last_print = t
            s = loop.state()
            r = s["rates"]
            peak = " ".join(f"{FINGER_NAMES[f]}={int(s['tactile'][f].max()):3d}" for f in fingers)
            print(
                f"t={t:4.1f}s target {s['target']} position {s['position']}  peak {peak}  "
                f"cmd {r['command_hz']} Hz, tactile {r['tactile_hz']} Hz"
            )
        time.sleep(0.01)
    loop.set_target([255] * 6)
    time.sleep(0.5)
    loop.stop()
