#!/usr/bin/env python3
"""Step 4: measure how fast you can read and command the hand, for several schedules.

    python examples/04_measure_rates.py --can can0              # read-only schedules
    python examples/04_measure_rates.py --can can0 --move       # also schedules that command
                                                                # (fingers twitch by 12/255)

All traffic of a hand shares one budget: the firmware serves one request at a time, about
10 ms per write and 12 ms per fingertip array. So tactile, position and command rates trade
against each other; this script shows the trade-off on your hand.
"""

import argparse
import os
import sys
import threading
import time

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
from l6hand import HandLoop  # noqa: E402
from l6hand.cli import add_hand_args, open_hand  # noqa: E402

ap = add_hand_args(argparse.ArgumentParser(description=__doc__))
ap.add_argument("--seconds", type=float, default=5.0, help="duration of each schedule")
ap.add_argument("--move", action="store_true", help="also run schedules that send commands")
a = ap.parse_args()

ALL = (0, 1, 2, 3, 4)
SCHEDULES = [
    # name, fingers, position_every, max_rate_hz, send commands
    ("position reads only", (), 1, None, False),
    ("5 fingertips", ALL, 0, None, False),
    ("5 fingertips + 1 position read per round", ALL, 1, None, False),
    ("thumb + index fingertips", (0, 1), 0, None, False),
]
if a.move:
    SCHEDULES += [
        ("commands only, 50 Hz", (), 0, 50, True),
        ("commands only, loop cap 100 Hz", (), 0, None, True),
        ("command + 5 fingertips per round", ALL, 0, None, True),
        ("command + thumb + index per round", (0, 1), 0, None, True),
    ]
    if not a.sim and input("The fingers will twitch. Continue? [y/N] ").lower() != "y":
        sys.exit()


def twitch(loop, stop):
    """Keep giving the loop a new target (index..little between 255 and 243), so that every
    round has something to send."""
    k = 0
    while not stop.is_set():
        d = k % 13
        loop.set_target([255, 255, 255 - d, 255 - d, 255 - d, 255 - d])
        k += 1
        time.sleep(0.002)


rows = []
with open_hand(a) as hand:
    hand.set_position([255] * 6)
    time.sleep(1.0)
    for name, fingers, pos_every, max_hz, move in SCHEDULES:
        loop = HandLoop(hand, fingers=fingers, position_every=pos_every, max_rate_hz=max_hz)
        if not fingers and not move:
            loop.max_rate_hz = 1000  # benchmark the reads themselves, not the 100 Hz idle cap
        before = hand.stats()
        stop = threading.Event()
        if move:
            threading.Thread(target=twitch, args=(loop, stop), daemon=True).start()
        loop.start()
        time.sleep(a.seconds)
        s = loop.state()
        stop.set()
        loop.stop()
        r = s["rates"]
        tac = [r["tactile_hz"][f] for f in fingers]
        lost = hand.stats()["tactile_lost"] - before["tactile_lost"]
        rows.append((name, r["command_hz"], r["position_hz"], np.mean(tac) if tac else 0.0, lost))
        print(f"done: {name}")
    hand.set_position([255] * 6)

print(f"\n{'schedule':44s} {'cmd/s':>6s} {'pos/s':>6s} {'tactile Hz/finger':>18s} {'lost':>5s}")
for name, c, p, t, lost in rows:
    print(f"{name:44s} {c:6.1f} {p:6.1f} {t:18.1f} {lost:5d}")
