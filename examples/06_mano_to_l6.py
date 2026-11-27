#!/usr/bin/env python3
"""Step 6: drive the hand from 21 MANO hand keypoints (e.g. from a hand-pose estimator).

    python examples/06_mano_to_l6.py                         # demo, no hand needed
    python examples/06_mano_to_l6.py --kp my_hand.npy        # (21, 3) metres, MANO root frame
    python examples/06_mano_to_l6.py --kp seq.npy --can can0 --send   # (T, 21, 3) -> hand moves

Keypoints must be wrist-centred in the MANO root frame: `R_root^T (joints - wrist)`, with
R_root the MANO global orientation, in MANO/OpenPose order. See l6hand/retarget.py.
"""

import argparse
import os
import sys
import time

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
from l6hand.cli import add_hand_args, open_hand  # noqa: E402
from l6hand.retarget import HUMAN_FLAT, l6_to_mano, mano_to_l6  # noqa: E402

ap = add_hand_args(argparse.ArgumentParser(description=__doc__))
ap.add_argument("--kp", help=".npy with (21, 3) or (T, 21, 3) keypoints")
ap.add_argument("--fps", type=float, default=15.0, help="playback rate for a sequence")
ap.add_argument("--send", action="store_true", help="send the result to the hand (it moves)")
a = ap.parse_args()

if a.kp:
    seq = np.load(a.kp).reshape(-1, 21, 3)
else:
    # Demo: a known L6 pose turned into keypoints and back, then a mean open human hand.
    demo_q = [200, 150, 90, 120, 160, 200]
    seq = np.stack([l6_to_mano(demo_q), HUMAN_FLAT])
    print(f"demo: keypoints of the L6 pose {demo_q}, then a mean open human hand")

hand = open_hand(a) if a.send else None
for kp in seq:
    q6, err = mano_to_l6(kp)
    print(f"L6 {list(q6)}   fit error {err:.1f} mm")
    if hand is not None:
        hand.set_position(q6)
        time.sleep(1.0 / a.fps)
if hand is not None:
    hand.close()
