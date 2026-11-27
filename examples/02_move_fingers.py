#!/usr/bin/env python3
"""Step 2: move the fingers. THE HAND MOVES: keep objects and fingers away from it.

    python examples/02_move_fingers.py --can can0 --side right

Positions are 0-255 per joint, 255 = extended, 0 = fully flexed, in the order
[thumb flexion, thumb abduction, index, middle, ring, little].
`set_position` returns at once; the fingers then move at the speed set with `set_speed`.
"""

import argparse
import os
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
from l6hand.cli import add_hand_args, open_hand  # noqa: E402
from l6hand.protocol import JOINT_NAMES, OPEN  # noqa: E402

ap = add_hand_args(argparse.ArgumentParser(description=__doc__))
ap.add_argument("--speed", type=int, default=120, help="0-255")
ap.add_argument("--torque", type=int, default=120, help="0-255")
ap.add_argument("--yes", action="store_true", help="do not ask before moving")
a = ap.parse_args()

if not a.sim and not a.yes and input("The hand will move. Continue? [y/N] ").lower() != "y":
    sys.exit()


def go(hand, q, wait=1.0):
    hand.set_position(q)
    time.sleep(wait)  # give the fingers time to get there
    print(f"  target {q}\n  reached {hand.read_position()}")


with open_hand(a) as hand:
    hand.set_speed(a.speed)
    hand.set_torque(a.torque)

    print("open")
    go(hand, OPEN)

    for j, name in enumerate(JOINT_NAMES):
        print(f"bend {name}")
        q = list(OPEN)
        q[j] = 100
        go(hand, q)

    print("close the four fingers (thumb stays open, so it cannot hit them)")
    go(hand, [255, 255, 0, 0, 0, 0])

    print("open again")
    go(hand, OPEN)
