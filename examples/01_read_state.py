#!/usr/bin/env python3
"""Step 1: read everything the hand can tell you. Read-only.

python examples/01_read_state.py --can can0 --side right
python examples/01_read_state.py --sim            # without hardware
"""

import argparse
import os
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
from l6hand.cli import add_hand_args, open_hand  # noqa: E402
from l6hand.protocol import JOINT_NAMES, decode_fault  # noqa: E402

ap = add_hand_args(argparse.ArgumentParser(description=__doc__))
ap.add_argument("--watch", action="store_true", help="keep printing the position")
a = ap.parse_args()

with open_hand(a) as hand:
    print("firmware   ", hand.read_firmware())
    print("serial     ", hand.read_serial())
    pos = hand.read_position()
    temp = hand.read_temperature()
    faults = hand.read_faults()
    if pos is None:
        sys.exit("the hand did not answer; run examples/00_find_hand.py first")
    print(f"\n{'joint':18s} {'position':>8s} {'temp C':>7s}  faults")
    for i, name in enumerate(JOINT_NAMES):
        f = ", ".join(decode_fault(faults[i])) if faults else "?"
        print(f"{name:18s} {pos[i]:8d} {temp[i] if temp else '?':>7}  {f or 'none'}")

    while a.watch:
        print("\rposition", hand.read_position(), end="", flush=True)
        time.sleep(0.05)
