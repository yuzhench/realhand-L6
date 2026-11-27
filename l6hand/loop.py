"""`HandLoop`: command the hand and read its position and tactile arrays at the same time.

The hand answers one request at a time (~10 ms per write, ~12 ms per fingertip array), so
the rates of the three streams share one budget of roughly 100 requests per second.
`HandLoop` runs all bus traffic of one hand in one thread, in a fixed order per round:

    1. send the newest target, if it changed since the last round
       (the hand answers a write with its position, so this also refreshes `position`);
    2. read the position, every `position_every` rounds, unless a target was just sent;
    3. read the tactile arrays of `fingers`, one after the other;
    4. if `max_rate_hz` is set, wait so that rounds do not run faster than that.

Typical settings and the rates they give on our hand (see README, "Rates"):
    HandLoop(hand)                                   commands, position, all five fingertips
    HandLoop(hand, fingers=(0, 1))                   faster thumb and index tactile
    HandLoop(hand, fingers=(), max_rate_hz=50)       control only, no tactile

    loop = HandLoop(hand).start()
    loop.set_target([255, 255, 100, 100, 100, 100])
    s = loop.state()      # position, target, tactile (5, 12, 6), per-finger age, rates
    loop.stop()
"""

from __future__ import annotations

import collections
import threading
import time

import numpy as np

from . import protocol as P


class _Rate:
    """Events per second over the last `window` seconds."""

    def __init__(self, window: float = 2.0) -> None:
        self.t = collections.deque()
        self.window = window

    def tick(self, now: float) -> None:
        self.t.append(now)

    def hz(self, now: float) -> float:
        while self.t and self.t[0] < now - self.window:
            self.t.popleft()
        if len(self.t) < 2:
            return 0.0
        return (len(self.t) - 1) / max(now - self.t[0], 1e-6)


class HandLoop:
    """Single-thread scheduler for one `L6Hand` (see the module docstring)."""

    def __init__(
        self,
        hand,
        fingers=(0, 1, 2, 3, 4),
        position_every: int = 1,
        max_rate_hz: float | None = None,
        on_position=None,
        on_tactile=None,
    ) -> None:
        self.hand = hand
        self.fingers = list(fingers)
        self.position_every = position_every  # 0 = never read; positions then come from writes
        self.max_rate_hz = max_rate_hz
        self.on_position = on_position  # fn(position list, t_ns), called in the receive thread
        self.on_tactile = on_tactile  # fn(finger, 12x6 array, t_ns), called in the loop thread

        self._lock = threading.Lock()
        self._target = None
        self._sent = None
        self._jobs = collections.deque()
        self._tactile = np.zeros((5, P.TOUCH_ROWS, P.TOUCH_COLS), np.uint8)
        self._tactile_t = [None] * 5
        self._r_cmd, self._r_pos, self._r_round = _Rate(), _Rate(), _Rate()
        self._r_tac = [_Rate() for _ in range(5)]
        self._run = False
        self._thread = None
        hand.on_frame = self._on_frame

    # ------------------------------------------------------------------ public

    def start(self) -> "HandLoop":
        self._run = True
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()
        return self

    def stop(self) -> None:
        self._run = False
        if self._thread is not None:
            self._thread.join(timeout=1.0)

    def set_target(self, q6) -> None:
        """New target positions; sent at the start of the next round."""
        with self._lock:
            self._target = self.hand._six(q6)

    def call(self, fn, wait: float | None = 1.0):
        """Run fn(hand) in the loop thread between two reads (e.g. set_speed).

        Returns fn's result, or None if wait is None or the call did not finish in time.
        """
        job = [fn, threading.Event(), None]
        self._jobs.append(job)
        if wait is None:
            return None
        return job[2] if job[1].wait(wait) else None

    def state(self) -> dict:
        now = time.monotonic()
        h = self.hand
        with self._lock:
            tac = self._tactile.copy()
            age = [None if t is None else now - t for t in self._tactile_t]
            target = None if self._target is None else list(self._target)
        return {
            "position": None if h.position is None else list(h.position),
            "target": target,
            "tactile": tac,
            "tactile_age": age,
            "rates": {
                "command_hz": round(self._r_cmd.hz(now), 1),
                "position_hz": round(self._r_pos.hz(now), 1),
                "round_hz": round(self._r_round.hz(now), 1),
                "tactile_hz": [round(r.hz(now), 1) for r in self._r_tac],
            },
            "stats": h.stats(),
            "link_age": h.link_age(),
        }

    # ------------------------------------------------------------------ internals

    def _on_frame(self, cmd, body, t_ns) -> None:
        if cmd == P.CMD_POSITION and len(body) == P.N_JOINTS:
            self._r_pos.tick(time.monotonic())
            if self.on_position is not None:
                self.on_position(list(body), t_ns)

    def _serve_jobs(self) -> None:
        while self._jobs:
            fn, done, _ = job = self._jobs.popleft()
            try:
                job[2] = fn(self.hand)
            except Exception as e:  # noqa: BLE001
                job[2] = e
            done.set()

    def _loop(self) -> None:
        n = 0
        while self._run:
            t0 = time.monotonic()
            self._serve_jobs()

            with self._lock:
                target = self._target
            wrote = False
            if target is not None and target != self._sent:
                if self.hand.set_position(target):
                    self._sent = target
                    wrote = True
                    self._r_cmd.tick(time.monotonic())

            if not wrote and self.position_every > 0 and n % self.position_every == 0:
                self.hand.read_position()

            for f in list(self.fingers):
                if not self._run:
                    break
                a = self.hand.read_tactile(f)
                if a is not None:
                    now = time.monotonic()
                    with self._lock:
                        self._tactile[f] = a
                        self._tactile_t[f] = now
                    self._r_tac[f].tick(now)
                    if self.on_tactile is not None:
                        self.on_tactile(f, a, time.monotonic_ns())

            n += 1
            self._r_round.tick(time.monotonic())
            if self.max_rate_hz:
                time.sleep(max(0.0, 1.0 / self.max_rate_hz - (time.monotonic() - t0)))
            elif not self.fingers:
                time.sleep(0.01)  # without tactile reads, cap the round rate at 100 Hz
