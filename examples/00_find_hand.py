#!/usr/bin/env python3
"""Step 0: is the hand there? Read-only: only 1-byte read requests are sent, so nothing moves.

    sudo ip link set can0 up type can bitrate 1000000
    python examples/00_find_hand.py --can can0

It asks both factory ids (0x27 right, 0x28 left) for firmware, serial number and position.
"""

import argparse
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
from l6hand import L6Hand  # noqa: E402
from l6hand.sim import SimBus  # noqa: E402

ap = argparse.ArgumentParser(
    description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
)
ap.add_argument("--can", default="can0")
ap.add_argument("--interface", default="socketcan")
ap.add_argument("--sim", action="store_true", help="try it on the simulated hand")
a = ap.parse_args()

found = 0
for side, hand_id in (("right", 0x27), ("left", 0x28)):
    bus = SimBus(0x27) if a.sim else None
    hand = L6Hand(a.can, side=side, interface=a.interface, bus=bus, timeout=0.2)
    fw = hand.read_firmware()
    if fw is None:
        print(f"0x{hand_id:02X} ({side}): no answer")
    else:
        found += 1
        print(f"0x{hand_id:02X} ({side}): firmware {fw}, serial {hand.read_serial()}")
        print(f"      position {hand.read_position()}  (255 = open, 0 = closed)")
    hand.close()

if not found:
    print(
        "\nNo hand answered. Check: the interface is up at 1 Mbit/s (`ip -details link show "
        f"{a.can}`), the hand has 24 V power, CAN_H/CAN_L are not swapped, and try without USB "
        "extension cables or hubs."
    )
