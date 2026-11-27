"""`L6Hand`: talk to one L6 hand over CAN.

    from l6hand import L6Hand
    with L6Hand("can0", side="right") as hand:
        print(hand.read_position())          # [255, 255, 255, 255, 255, 255] = open
        hand.set_position([255, 255, 120, 120, 120, 120])
        print(hand.read_tactile(1))           # 12 x 6 array of the index fingertip

How the bus works, and why this class is written the way it is:
  * The hand never sends anything on its own. Every value is the reply to a request.
  * A background thread receives every frame and stores the latest value of each kind.
  * The firmware handles one request at a time. A tactile request takes ~10 ms before the
    first row comes back, and if another request arrives in that time the tactile reply is
    dropped. So every write and every request-and-wait goes through one lock: within one
    process, nothing can interrupt a tactile read. Calls from several threads are safe but
    are served one after the other.
  * A position write is answered with a position frame, so `position` stays fresh while
    you send commands even if you never call `read_position()`.
"""

from __future__ import annotations

import threading
import time

import numpy as np

from . import protocol as P

# Row index of a tactile reply: byte 1 is 0x00, 0x10, ..., 0xB0 for rows 0..11
# (high nibble = row, low nibble = first column, which is always 0 for full rows).
_ROW_OF_CODE = {r * 16: r for r in range(P.TOUCH_ROWS)}


class L6Hand:
    """One L6 hand on one CAN interface.

    channel / interface: passed to python-can (`interface="socketcan"` on Linux).
    bus: an already opened python-can bus (e.g. `l6hand.sim.SimBus`); overrides channel.
    """

    def __init__(
        self,
        channel: str = "can0",
        side: str = "right",
        hand_id: int | None = None,
        interface: str = "socketcan",
        bus=None,
        timeout: float = 0.05,
        frame_gap: float = 0.002,
    ) -> None:
        self.side = side
        self.hand_id = P.HAND_ID[side] if hand_id is None else hand_id
        self.timeout = timeout  # default wait for a reply, seconds
        self.frame_gap = frame_gap  # pause after every sent frame, seconds
        if bus is None:
            import can

            bus = can.Bus(channel=channel, interface=interface)
        self.bus = bus

        self._io = threading.RLock()  # one transaction on the bus at a time
        self._st = threading.Lock()  # protects the stored state below

        # Latest values received (None until the first reply).
        self.position = None
        self.temperature = None
        self.faults = None
        self.firmware = None
        self.serial = None
        self._serial_parts: dict = {}
        self.last_rx = None  # time.monotonic() of the last frame from the hand

        # Counters.
        self.n_tx = 0
        self.n_rx = 0
        self.n_malformed = 0
        self.n_tactile_ok = 0
        self.n_tactile_lost = 0

        # Reply events.
        self._got = {
            c: threading.Event()
            for c in (P.CMD_POSITION, P.CMD_TEMPERATURE, P.CMD_FAULT, P.CMD_FIRMWARE)
        }
        self._serial_done = threading.Event()
        self._tac_cmd = None  # tactile command whose rows are being collected
        self._tac_buf = None
        self._tac_rows: set = set()
        self._tac_done = threading.Event()

        # Optional callback fn(cmd, data, t_ns) for every frame from the hand, called in the
        # receive thread (t_ns = time.monotonic_ns()). Use it for recording; keep it short.
        self.on_frame = None

        self._running = True
        self._rx_thread = threading.Thread(target=self._rx_loop, daemon=True)
        self._rx_thread.start()

    # ------------------------------------------------------------------ sending

    def _send(self, data: list) -> bool:
        import can

        msg = can.Message(arbitration_id=self.hand_id, data=data, is_extended_id=False)
        with self._io:
            for _ in range(3):
                try:
                    self.bus.send(msg)
                    self.n_tx += 1
                    time.sleep(self.frame_gap)
                    return True
                except can.CanError:
                    time.sleep(0.002)  # adapter queue full: wait and retry
            return False

    @staticmethod
    def _six(values) -> list:
        """Six ints in 0-255; a single number is repeated six times."""
        if np.isscalar(values):
            values = [values] * P.N_JOINTS
        values = list(values)
        if len(values) != P.N_JOINTS:
            raise ValueError(f"expected {P.N_JOINTS} values, got {len(values)}")
        return [int(min(255, max(0, round(float(v))))) for v in values]

    def set_position(self, q6) -> bool:
        """Move to six target positions (0 = flexed, 255 = extended). Returns at once."""
        return self._send([P.CMD_POSITION] + self._six(q6))

    def set_speed(self, v) -> bool:
        """Joint speeds, 0-255 (one number or six). Sent twice, as the vendor SDK does."""
        data = [P.CMD_SPEED] + self._six(v)
        return self._send(data) and self._send(data)

    def set_torque(self, t) -> bool:
        """Joint torque limits, 0-255 (one number or six)."""
        return self._send([P.CMD_TORQUE] + self._six(t))

    def clear_faults(self, mask=(1, 1, 1, 1, 1, 1)) -> bool:
        """Clear the fault flags of the joints selected by mask (1 = clear)."""
        return self._send([P.CMD_CLEAR_FAULT] + [1 if m else 0 for m in mask])

    # ------------------------------------------------------------------ reading

    def _ask(self, cmd: int, timeout: float | None):
        ev = self._got[cmd]
        with self._io:
            ev.clear()
            if not self._send([cmd]):
                return False
            return ev.wait(self.timeout if timeout is None else timeout)

    def read_position(self, timeout: float | None = None):
        """Current positions (six ints), or None if the hand did not answer."""
        if not self._ask(P.CMD_POSITION, timeout):
            return None
        with self._st:
            return list(self.position)

    def read_temperature(self, timeout: float | None = None):
        """Six joint temperatures (deg C), or None."""
        if not self._ask(P.CMD_TEMPERATURE, timeout):
            return None
        with self._st:
            return list(self.temperature)

    def read_faults(self, timeout: float | None = None):
        """Six fault bytes (0 = no fault; `protocol.decode_fault` names the bits), or None."""
        if not self._ask(P.CMD_FAULT, timeout):
            return None
        with self._st:
            return list(self.faults)

    def read_firmware(self, timeout: float | None = None):
        """Firmware version string such as "2.3.7", or None."""
        return self.firmware if self._ask(P.CMD_FIRMWARE, timeout) else None

    def read_serial(self, timeout: float = 0.3):
        """Factory serial number (the code printed on the back of the hand), or None."""
        with self._io:
            with self._st:
                self._serial_parts = {}
            self._serial_done.clear()
            if not self._send([P.CMD_SERIAL]):
                return None
            self._serial_done.wait(timeout)  # set after every fragment
            time.sleep(0.02)  # let the remaining fragments arrive
        with self._st:
            parts = self._serial_parts
            if not parts:
                return None
            raw = b"".join(bytes(parts[i]) for i in sorted(parts))
        self.serial = raw.decode("ascii", "replace").rstrip("\x00")
        return self.serial

    def read_tactile(self, finger: int, timeout: float | None = None):
        """12 x 6 uint8 array of one fingertip (0 thumb ... 4 little), or None if lost.

        Row 0 is the first row the firmware sends. Values are raw readings (0-255), not
        calibrated forces.
        """
        cmd = P.TOUCH_CMDS[finger]
        with self._io:
            with self._st:
                self._tac_cmd = cmd
                self._tac_buf = np.zeros((P.TOUCH_ROWS, P.TOUCH_COLS), np.uint8)
                self._tac_rows = set()
            self._tac_done.clear()
            ok = self._send([cmd, P.TOUCH_FULL_SIZE])
            # ~12 ms if the hand is idle, longer if a write was just sent before.
            ok = ok and self._tac_done.wait(0.05 if timeout is None else timeout)
            with self._st:
                self._tac_cmd = None
                frame = self._tac_buf
                if ok:
                    self.n_tactile_ok += 1
                else:
                    self.n_tactile_lost += 1
        return frame.copy() if ok else None

    def read_all_tactile(self, fingers=range(5), timeout: float | None = None) -> np.ndarray:
        """(5, 12, 6) array; fingers not requested or lost stay zero."""
        out = np.zeros((5, P.TOUCH_ROWS, P.TOUCH_COLS), np.uint8)
        for f in fingers:
            a = self.read_tactile(f, timeout)
            if a is not None:
                out[f] = a
        return out

    # ------------------------------------------------------------------ receiving

    def _rx_loop(self) -> None:
        while self._running:
            try:
                msg = self.bus.recv(timeout=0.2)
            except Exception:  # noqa: BLE001  (bus closed or adapter unplugged)
                time.sleep(0.05)
                continue
            if msg is None or not msg.data:
                continue
            # Replies use the hand id; some firmware versions answer on id + 8.
            if msg.arbitration_id not in (self.hand_id, self.hand_id + 8):
                continue
            data = list(msg.data)
            t_ns = time.monotonic_ns()
            self._dispatch(data[0], data[1:])
            cb = self.on_frame
            if cb is not None:
                try:
                    cb(data[0], data[1:], t_ns)
                except Exception:  # noqa: BLE001  (a callback error must not stop receiving)
                    pass

    def _dispatch(self, cmd: int, body: list) -> None:
        with self._st:
            self.n_rx += 1
            self.last_rx = time.monotonic()
            # Status replies have exactly 6 data bytes. While tactile rows are streaming the
            # firmware sometimes sends frames with a status code but a different length;
            # they are counted and ignored instead of being read as positions or faults.
            if cmd in (P.CMD_POSITION, P.CMD_TEMPERATURE, P.CMD_FAULT):
                if len(body) != P.N_JOINTS:
                    self.n_malformed += 1
                    return
                if cmd == P.CMD_POSITION:
                    self.position = body
                elif cmd == P.CMD_TEMPERATURE:
                    self.temperature = body
                else:
                    self.faults = body
                self._got[cmd].set()
            elif cmd == P.CMD_FIRMWARE and len(body) >= 3:
                self.firmware = ".".join(str(b) for b in body[:3])
                self._got[cmd].set()
            elif cmd == P.CMD_SERIAL and len(body) >= 2:
                self._serial_parts[body[0]] = body[1:]  # byte 1 = fragment start address
                self._serial_done.set()
            elif cmd in P.TOUCH_CMDS:
                # Only rows of the finger currently requested are kept, and the buffer is
                # cleared before every request, so rows of two reads never get mixed.
                if cmd != self._tac_cmd or len(body) != 1 + P.TOUCH_COLS:
                    return
                row = _ROW_OF_CODE.get(body[0])
                if row is None:
                    return
                self._tac_buf[row] = body[1:]
                self._tac_rows.add(row)
                if len(self._tac_rows) == P.TOUCH_ROWS:
                    self._tac_done.set()

    # ------------------------------------------------------------------ misc

    def link_age(self):
        """Seconds since the last frame from the hand, or None if it never answered."""
        return None if self.last_rx is None else time.monotonic() - self.last_rx

    def stats(self) -> dict:
        return {
            "tx": self.n_tx,
            "rx": self.n_rx,
            "malformed": self.n_malformed,
            "tactile_ok": self.n_tactile_ok,
            "tactile_lost": self.n_tactile_lost,
        }

    def close(self) -> None:
        self._running = False
        self._rx_thread.join(timeout=0.5)
        try:
            self.bus.shutdown()
        except Exception:  # noqa: BLE001
            pass

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()
