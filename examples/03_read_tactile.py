#!/usr/bin/env python3
"""Step 3: read the fingertip tactile arrays. Read-only. Press a fingertip and watch.

    python examples/03_read_tactile.py --can can0

Each fingertip has a 12 x 6 array of raw readings 0-255 (not calibrated to force). One
fingertip takes ~12 ms to read, so all five refresh at ~16 Hz at most.
Which physical end of the pad row 0 is has not been documented by the vendor; press near the
tip and see which rows light up on your hand.
"""

import argparse
import os
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
from l6hand.cli import add_hand_args, open_hand  # noqa: E402
from l6hand.protocol import FINGER_NAMES  # noqa: E402

SHADES = " .:-=+*#%@"

ap = add_hand_args(argparse.ArgumentParser(description=__doc__))
ap.add_argument("--fingers", default="0,1,2,3,4", help="e.g. 0,1 for thumb and index only")
a = ap.parse_args()
fingers = [int(f) for f in a.fingers.split(",")]


def ascii_frames(frames):
    """Fingertip arrays side by side, one character per taxel."""
    lines = ["   ".join(f"{FINGER_NAMES[f]:<6s}" for f in fingers)]
    for r in range(12):
        lines.append(
            "   ".join(
                "".join(SHADES[min(9, int(v) * 10 // 256)] for v in frames[f][r]) for f in fingers
            )
        )
    return "\n".join(lines)


with open_hand(a) as hand:
    t0, n = time.monotonic(), 0
    while True:
        frames = hand.read_all_tactile(fingers)
        n += 1
        hz = n / (time.monotonic() - t0)
        peak = " ".join(f"{FINGER_NAMES[f]}={frames[f].max():3d}" for f in fingers)
        print("\033[2J\033[H" + ascii_frames(frames))
        print(f"\npeak {peak}   {hz:.1f} reads/s per finger   {hand.stats()}")
