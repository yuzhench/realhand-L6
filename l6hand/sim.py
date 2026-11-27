"""`SimBus`: a simulated L6 hand behind a python-can style bus, to try the code without hardware.

    from l6hand import L6Hand
    from l6hand.sim import SimBus
    hand = L6Hand(bus=SimBus())

The timing follows what we measured on a real hand: a write occupies the firmware for ~10 ms,
a position read ~1 ms, a fingertip array ~10.3 ms until the first row and then 12 rows
within ~1.6 ms. Requests are served one at a time; a tactile read is dropped if another
request arrives while it is being prepared; after 8 palm requests (0xB6) the simulated
firmware stops answering, like the real one. The fingers move towards their targets at a
speed set by the speed command, and a finger closed past ~110 reports a pressure blob.
It is a teaching aid, not a physical model.
"""

from __future__ import annotations

import queue
import threading
import time

import can
import numpy as np

from . import protocol as P

_WRITE_S = 0.010
_READ_S = 0.001
_TOUCH_PREP_S = 0.0103
_TOUCH_ROW_S = 0.00014
_FULL_STROKE_S = 0.35  # 255 -> 0 at speed 255


class SimBus:
    """Minimal stand-in for a python-can bus with one simulated hand on it."""

    def __init__(self, hand_id: int = P.HAND_ID["right"]) -> None:
        self.hand_id = hand_id
        self._req: queue.Queue = queue.Queue()
        self._out: queue.Queue = queue.Queue()
        self._lock = threading.Lock()
        self.pos = np.full(6, 255.0)
        self.target = np.full(6, 255.0)
        self.speed = np.full(6, 120.0)
        self.torque = np.full(6, 120.0)
        self.palm_requests = 0
        self.hung = False
        self._run = True
        self._t_last = time.monotonic()
        threading.Thread(target=self._firmware, daemon=True).start()

    # python-can interface -------------------------------------------------------------

    def send(self, msg, timeout=None) -> None:
        if msg.arbitration_id == self.hand_id:
            self._req.put(list(msg.data))

    def recv(self, timeout=None):
        try:
            return self._out.get(timeout=timeout)
        except queue.Empty:
            return None

    def shutdown(self) -> None:
        self._run = False

    # simulated hand -------------------------------------------------------------------

    def _reply(self, data) -> None:
        self._out.put(can.Message(arbitration_id=self.hand_id, data=data, is_extended_id=False))

    def _move(self) -> None:
        """Advance the fingers towards their targets."""
        now = time.monotonic()
        dt, self._t_last = now - self._t_last, now
        step = 255.0 / _FULL_STROKE_S * (np.maximum(self.speed, 1) / 255.0) * dt
        self.pos += np.clip(self.target - self.pos, -step, step)

    def _tactile(self, finger: int) -> np.ndarray:
        """A pressure blob that grows as the finger closes past ~110."""
        q = self.pos[0] if finger == 0 else self.pos[finger + 1]
        a = np.zeros((P.TOUCH_ROWS, P.TOUCH_COLS))
        if q < 110:
            r, c = np.mgrid[0 : P.TOUCH_ROWS, 0 : P.TOUCH_COLS]
            a = (110 - q) * 1.8 * np.exp(-((r - 4.5) ** 2 / 6.0 + (c - 2.5) ** 2 / 3.0))
        return np.clip(a, 0, 255).astype(np.uint8)

    def _firmware(self) -> None:
        while self._run:
            with self._lock:
                self._move()
            try:
                d = self._req.get(timeout=0.005)
            except queue.Empty:
                continue
            if self.hung:
                continue
            cmd, body = d[0], d[1:]
            with self._lock:
                self._move()
                pos = [int(round(v)) for v in self.pos]
            if cmd == P.PALM_CMD_NEVER_SEND:
                self.palm_requests += 1
                self.hung = self.palm_requests >= 8
            elif cmd == P.CMD_POSITION and len(body) == 6:
                self._reply([P.CMD_POSITION] + pos)
                with self._lock:
                    self.target = np.array(body, float)
                time.sleep(_WRITE_S)
            elif cmd == P.CMD_POSITION:
                time.sleep(_READ_S)
                self._reply([P.CMD_POSITION] + pos)
            elif cmd in (P.CMD_SPEED, P.CMD_TORQUE) and len(body) == 6:
                with self._lock:
                    if cmd == P.CMD_SPEED:
                        self.speed = np.array(body, float)
                    else:
                        self.torque = np.array(body, float)
                self._reply([cmd] + body)
                time.sleep(_WRITE_S)
            elif cmd == P.CMD_CLEAR_FAULT:
                time.sleep(_WRITE_S)
            elif cmd == P.CMD_TEMPERATURE:
                time.sleep(_READ_S)
                self._reply([cmd, 31, 31, 32, 31, 30, 31])
            elif cmd == P.CMD_FAULT:
                time.sleep(_READ_S)
                self._reply([cmd, 0, 0, 0, 0, 0, 0])
            elif cmd == P.CMD_FIRMWARE:
                time.sleep(_READ_S)
                self._reply([cmd, 2, 3, 7])
            elif cmd == P.CMD_SERIAL:
                text = b"SIM-L6-R-0000000000\x00\x00\x00\x00\x00"
                for i in range(0, 24, 6):
                    self._reply([cmd, i] + list(text[i : i + 6]))
            elif cmd in P.TOUCH_CMDS:
                t_end = time.monotonic() + _TOUCH_PREP_S
                while time.monotonic() < t_end:
                    time.sleep(0.0005)
                waiting = list(self._req.queue)
                if any(w[0] not in P.TOUCH_CMDS for w in waiting):
                    continue  # another kind of request arrived meanwhile: this read is lost
                with self._lock:
                    a = self._tactile(P.TOUCH_CMDS.index(cmd))
                for r in range(P.TOUCH_ROWS):
                    self._reply([cmd, r * 16] + [int(v) for v in a[r]])
                    time.sleep(_TOUCH_ROW_S)
