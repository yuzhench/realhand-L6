"""Map between 21 MANO hand keypoints and the six L6 joint values (right hand).

    from l6hand.retarget import mano_to_l6, l6_to_mano
    kp = l6_to_mano([255, 255, 120, 120, 120, 120])    # (21, 3) metres, MANO root frame
    q6, err_mm = mano_to_l6(kp)                         # back to six values, fit error in mm

Keypoint frame: wrist-centred MANO root frame, i.e. `R_root^T (joints - wrist)` where R_root
is the MANO global orientation; OpenPose/MANO joint order (0 wrist, 1-4 thumb, 5-8 index,
9-12 middle, 13-16 ring, 17-20 little). Units: metres.

How the two hands are lined up (done once, from the open hands):
  * The MANO wrist (point 0) is placed WRIST_SHIFT = 30.5 mm along the hand's +z axis from the
    mounting face. That puts it ~93 mm from the middle-finger MCP, as on a human hand.
  * R0, the rotation from the MANO root frame to the hand frame, is the best rigid fit
    (Kabsch) between a mean open human hand (HUMAN_FLAT) and the open L6 (all 255).

mano_to_l6: in the hand frame, each finger's four points depend on one joint value only and
the thumb's on two, so every finger is solved separately by nearest neighbour over all 256
values (thumb: a 2-D grid, then a local search). The five points that never move on the L6
(wrist and MCPs) are ignored. Human hands of other sizes still map sensibly, because each
finger takes the value whose shape is closest; the returned error tells how close.

Only the right hand is implemented: the mean human hand and R0 were made for a right hand.
"""

from __future__ import annotations

import numpy as np

from .fk import L6FK

WRIST_SHIFT = 0.0305  # metres along hand_base +z from the mounting face to the MANO wrist

# Mean open human RIGHT hand in the MANO root frame (metres), from the most extended frames
# of 55 recorded episodes. Middle MCP at -x, index towards +z, little towards -z.
HUMAN_FLAT = np.array(
    [
        [0.0, 0.0, 0.0],
        [-0.02456, -0.01722, 0.02324],
        [-0.04701, -0.03232, 0.03512],
        [-0.07107, -0.04549, 0.03868],
        [-0.09899, -0.06294, 0.03684],
        [-0.08702, -0.00508, 0.01953],
        [-0.1185, -0.01493, 0.02033],
        [-0.13098, -0.03129, 0.01758],
        [-0.14257, -0.05082, 0.0171],
        [-0.09389, -0.00173, -0.00375],
        [-0.11914, -0.01821, -0.00916],
        [-0.12941, -0.03659, -0.01111],
        [-0.13672, -0.05714, -0.01125],
        [-0.08101, -0.0048, -0.02688],
        [-0.10317, -0.01989, -0.03029],
        [-0.11152, -0.03939, -0.03055],
        [-0.11506, -0.05667, -0.0292],
        [-0.06885, -0.01159, -0.04352],
        [-0.0827, -0.0244, -0.04856],
        [-0.08884, -0.03913, -0.04681],
        [-0.09193, -0.04998, -0.04318],
    ]
)
# Points used for the fit: wrist, the real joints and tips of the four fingers, and the thumb
# tip. Synthetic points (2, 7, 11, 15, 19) and the near-degenerate thumb base (1, 3) are left out.
KABSCH_IDX = [0, 5, 6, 8, 9, 10, 12, 13, 14, 16, 17, 18, 20, 4]

FINGER_PTS = {2: [5, 6, 7, 8], 3: [9, 10, 11, 12], 4: [13, 14, 15, 16], 5: [17, 18, 19, 20]}
THUMB_PTS = [1, 2, 3, 4]
_Z = np.array([0.0, 0.0, 1.0])


def kabsch(P: np.ndarray, Q: np.ndarray) -> np.ndarray:
    """Rotation R (det +1) minimising |R p - q| over paired rows of P and Q (both centred)."""
    Pc, Qc = P - P.mean(0), Q - Q.mean(0)
    U, _, Vt = np.linalg.svd(Pc.T @ Qc)
    d = np.sign(np.linalg.det(Vt.T @ U.T))
    return Vt.T @ np.diag([1.0, 1.0, d]) @ U.T


class Retargeter:
    """Lookup tables for one hand. Building them takes about a second."""

    def __init__(self, side: str = "right", thumb_grid_step: int = 3) -> None:
        if side != "right":
            raise NotImplementedError("only the right hand is implemented (see module docstring)")
        self.fk = L6FK(side)
        open_hb = self.fk(np.full(6, 255.0))
        self.R0 = kabsch(HUMAN_FLAT[KABSCH_IDX], (open_hb - _Z * WRIST_SHIFT)[KABSCH_IDX])

        # Points that never move (wrist and the five MCPs).
        rng = np.random.default_rng(1)
        J = np.stack([self.fk(rng.uniform(0, 255, 6)) for _ in range(16)])
        self.fixed = [i for i in range(21) if np.abs(J[:, i] - J[0, i]).max() < 1e-9]
        self.fixed_hb = J[0]

        # Finger tables: the four points of each finger for every value 0..255.
        base = np.full(6, 255.0)
        self.tab = {}
        for ch, pts in FINGER_PTS.items():
            T = np.zeros((256, 4, 3))
            for v in range(256):
                q = base.copy()
                q[ch] = v
                T[v] = self.fk(q)[pts]
            self.tab[ch] = T
        # Thumb table on a coarse 2-D grid (flexion x abduction).
        self.grid = np.arange(0, 256, thumb_grid_step)
        TT = np.zeros((len(self.grid), len(self.grid), 4, 3))
        for i, a in enumerate(self.grid):
            for j, b in enumerate(self.grid):
                q = base.copy()
                q[0], q[1] = a, b
                TT[i, j] = self.fk(q)[THUMB_PTS]
        self.thumb_tab = TT

    def l6_to_mano(self, q6) -> np.ndarray:
        """(21, 3) keypoints of an L6 pose in the wrist-centred MANO root frame.

        Point 0 is the MANO wrist (the origin), WRIST_SHIFT from the mounting face; the fk
        point 0 is the mounting face itself, so it is replaced here.
        """
        J = self.fk(np.asarray(q6, float))
        kp = (self.R0.T @ (J - _Z * WRIST_SHIFT).T).T
        kp[0] = 0.0
        return kp

    def mano_to_hand_frame(self, kp: np.ndarray) -> np.ndarray:
        """MANO root frame -> hand_base_link frame."""
        return (self.R0 @ np.asarray(kp, float).T).T + _Z * WRIST_SHIFT

    def mano_to_l6(self, kp: np.ndarray):
        """21 MANO keypoints -> (six ints 0-255, RMS fit error in mm over the 20 points)."""
        K = self.mano_to_hand_frame(kp)
        K[self.fixed] = self.fixed_hb[self.fixed]  # the L6 cannot move these points
        q = np.zeros(6, int)
        err2 = 0.0
        for ch, pts in FINGER_PTS.items():
            d = ((self.tab[ch] - K[pts]) ** 2).sum((1, 2))
            q[ch] = int(np.argmin(d))
            err2 += d[q[ch]]
        # Thumb: best grid cell, then every value within one grid step around it.
        Kt = K[THUMB_PTS]
        d = ((self.thumb_tab - Kt) ** 2).sum((2, 3))
        i, j = np.unravel_index(int(np.argmin(d)), d.shape)
        best = (d[i, j], int(self.grid[i]), int(self.grid[j]))
        step = int(self.grid[1] - self.grid[0])
        base = np.full(6, 255.0)
        for a in range(max(0, best[1] - step), min(255, best[1] + step) + 1):
            for b in range(max(0, best[2] - step), min(255, best[2] + step) + 1):
                qq = base.copy()
                qq[0], qq[1] = a, b
                e = ((self.fk(qq)[THUMB_PTS] - Kt) ** 2).sum()
                if e < best[0]:
                    best = (e, a, b)
        q[0], q[1] = best[1], best[2]
        err2 += best[0]
        return [int(v) for v in q], float(np.sqrt(err2 / 20) * 1e3)


_CACHE: dict = {}


def _get(side: str) -> Retargeter:
    if side not in _CACHE:
        _CACHE[side] = Retargeter(side)
    return _CACHE[side]


def mano_to_l6(kp, side: str = "right"):
    """21 MANO keypoints (wrist-centred MANO root frame, metres) -> (q6, rms error in mm)."""
    return _get(side).mano_to_l6(kp)


def l6_to_mano(q6, side: str = "right") -> np.ndarray:
    """Six L6 values -> (21, 3) keypoints in the wrist-centred MANO root frame."""
    return _get(side).l6_to_mano(q6)
