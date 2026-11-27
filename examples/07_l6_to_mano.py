#!/usr/bin/env python3
"""Step 7: read the hand and express its pose as 21 MANO keypoints. Read-only.

    python examples/07_l6_to_mano.py --can can0          # from the real hand
    python examples/07_l6_to_mano.py --q 255,255,120,120,120,120 --plot

Two frames are available: the hand's own frame (l6hand.fk.l6_fk, origin on the mounting
face) and the wrist-centred MANO root frame (l6hand.retarget.l6_to_mano).
"""

import argparse
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
from l6hand.cli import add_hand_args, open_hand  # noqa: E402
from l6hand.fk import BONES, KEYPOINT_NAMES  # noqa: E402
from l6hand.retarget import l6_to_mano  # noqa: E402

ap = add_hand_args(argparse.ArgumentParser(description=__doc__))
ap.add_argument("--q", help="six values instead of reading the hand, e.g. 255,255,120,120,120,120")
ap.add_argument("--plot", action="store_true", help="3-D plot (needs matplotlib)")
a = ap.parse_args()

if a.q:
    q6 = [int(v) for v in a.q.split(",")]
else:
    with open_hand(a) as hand:
        q6 = hand.read_position()
    if q6 is None:
        sys.exit("the hand did not answer")
print("L6 position", q6)

kp = l6_to_mano(q6)
for i, (n, p) in enumerate(zip(KEYPOINT_NAMES, kp)):
    print(f"  {i:2d} {n:12s} {np.round(p * 1000, 1)} mm")

if a.plot:
    import matplotlib.pyplot as plt

    ax = plt.figure().add_subplot(projection="3d")
    for i, j in BONES:
        ax.plot(*zip(kp[i], kp[j]), "o-", color="tab:blue")
    ax.set_box_aspect((1, 1, 1))
    ax.set_title("L6 pose as MANO keypoints (m)")
    plt.show()
