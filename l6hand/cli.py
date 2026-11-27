"""Command-line options shared by the examples and the web panel."""

from __future__ import annotations

import argparse

from .hand import L6Hand


def add_hand_args(ap: argparse.ArgumentParser) -> argparse.ArgumentParser:
    ap.add_argument("--can", default="can0", help="CAN interface (default can0)")
    ap.add_argument("--side", default="right", choices=["right", "left"])
    ap.add_argument("--id", type=lambda s: int(s, 0), help="CAN id, if not the factory 0x27/0x28")
    ap.add_argument("--interface", default="socketcan", help="python-can interface name")
    ap.add_argument("--sim", action="store_true", help="use the simulated hand instead of CAN")
    return ap


def open_hand(a: argparse.Namespace) -> L6Hand:
    if a.sim:
        from .sim import SimBus

        return L6Hand(
            side=a.side, hand_id=a.id, bus=SimBus(a.id or (0x27 if a.side == "right" else 0x28))
        )
    return L6Hand(a.can, side=a.side, hand_id=a.id, interface=a.interface)
