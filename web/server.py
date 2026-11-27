#!/usr/bin/env python3
"""Local web panel for one L6 hand: joint sliders, live tactile heat maps, rates, faults.

    python web/server.py --can can0 --side right       # then open http://127.0.0.1:8765/
    python web/server.py --sim                         # simulated hand, no hardware

Standard library only (plus the l6hand package). All bus traffic runs in one `HandLoop`;
the page polls /api/state and posts new targets. At start the target is set to the current
position, so nothing moves until you touch a slider or a preset.
"""

from __future__ import annotations

import argparse
import json
import os
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, ".."))
from l6hand import HandLoop  # noqa: E402
from l6hand.cli import add_hand_args, open_hand  # noqa: E402
from l6hand.protocol import FINGER_NAMES, JOINT_NAMES, decode_fault  # noqa: E402


class Panel:
    def __init__(self, a) -> None:
        self.hand = open_hand(a)
        self.info = {
            "side": a.side,
            "can": "simulated" if a.sim else a.can,
            "firmware": self.hand.read_firmware(),
            "serial": self.hand.read_serial(),
            "joints": JOINT_NAMES,
            "fingers": FINGER_NAMES,
        }
        self.temperature = None
        self.faults = None
        self.loop = HandLoop(self.hand, fingers=range(5), position_every=1)
        pos = self.hand.read_position()
        if pos is not None:
            self.loop.set_target(pos)  # hold the current pose: nothing moves at start
        self.loop.start()
        threading.Thread(target=self._slow_reads, daemon=True).start()

    def _slow_reads(self) -> None:
        """Temperatures and faults every 2 s, between the loop's reads."""
        while True:
            r = self.loop.call(lambda h: (h.read_temperature(), h.read_faults()), wait=1.0)
            if isinstance(r, tuple):
                self.temperature, self.faults = r
            time.sleep(2.0)

    def state(self) -> dict:
        s = self.loop.state()
        s["tactile"] = s["tactile"].tolist()
        s["temperature"] = self.temperature
        s["faults"] = self.faults
        s["fault_text"] = None if self.faults is None else [decode_fault(c) for c in self.faults]
        s["config"] = {"fingers": self.loop.fingers, "position_every": self.loop.position_every}
        s["info"] = self.info
        return s

    def post(self, path: str, body: dict):
        if path == "/api/target":
            self.loop.set_target(body["q"])
        elif path == "/api/speed":
            self.loop.call(lambda h: h.set_speed(int(body["value"])))
        elif path == "/api/torque":
            self.loop.call(lambda h: h.set_torque(int(body["value"])))
        elif path == "/api/clear_faults":
            self.loop.call(lambda h: h.clear_faults())
        elif path == "/api/loop":
            self.loop.fingers = [int(f) for f in body.get("fingers", self.loop.fingers)]
            self.loop.position_every = int(body.get("position_every", self.loop.position_every))
        else:
            return False
        return True


def make_handler(panel: Panel):
    page = open(os.path.join(HERE, "index.html"), "rb").read()

    class Handler(BaseHTTPRequestHandler):
        def _send(self, code: int, body: bytes, ctype: str) -> None:
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):  # noqa: N802
            if self.path in ("/", "/index.html"):
                self._send(200, page, "text/html; charset=utf-8")
            elif self.path == "/api/state":
                self._send(200, json.dumps(panel.state()).encode(), "application/json")
            else:
                self._send(404, b"not found", "text/plain")

        def do_POST(self):  # noqa: N802
            n = int(self.headers.get("Content-Length") or 0)
            try:
                body = json.loads(self.rfile.read(n) or b"{}")
                ok = panel.post(self.path, body)
            except Exception as e:  # noqa: BLE001
                self._send(400, str(e).encode(), "text/plain")
                return
            self._send(200 if ok else 404, b"{}", "application/json")

        def log_message(self, *args):
            pass

    return Handler


def main() -> None:
    ap = add_hand_args(argparse.ArgumentParser(description=__doc__))
    ap.add_argument("--port", type=int, default=8765)
    a = ap.parse_args()
    panel = Panel(a)
    if panel.info["firmware"] is None:
        print("warning: the hand did not answer; the panel starts anyway (check power and CAN)")
    srv = ThreadingHTTPServer(("127.0.0.1", a.port), make_handler(panel))
    print(f"L6 panel on http://127.0.0.1:{a.port}/  (Ctrl-C to stop)", flush=True)
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        panel.loop.stop()
        panel.hand.close()


if __name__ == "__main__":
    main()
