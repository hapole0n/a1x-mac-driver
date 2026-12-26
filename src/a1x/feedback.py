"""Which angles can be believed. One wrong frame must neither become the pose of the arm nor move it."""

from __future__ import annotations

from collections import deque

import numpy as np

from a1x.model import Model
from a1x.protocol import Feedback

PERIOD = 0.005  # between two frames of the arm
BEYOND_LIMITS = 0.1  # rad that a joint may read outside its limits: zero offset and the way to the hard stop
COMMANDED_SPEED = 3.0  # rad/s, five times the hard cap of the driver: an arm that follows targets is never faster
NOISE = 0.003  # rad between two frames of a joint that stands still
STEADY_FRAMES = 10
STEADY_SPREAD = 0.01  # rad between the smallest and the largest of these frames
NEWEST = 3  # so many of the last frames must not all be the same
STEADY_AGE = 0.25  # s in which they have to arrive


class Tracker:
    """Compares every frame with the one before it.

    A frame is refused if a joint is outside its limits or further away than it can have moved in the meantime. The very
    first pose, and a new pose after a gap, need two frames in a row that agree.
    """

    def __init__(self, model: Model) -> None:
        self.low, self.high = model.lower - BEYOND_LIMITS, model.upper + BEYOND_LIMITS
        self.speed = np.array([j.velocity for j in model.joints])
        self.refused = 0
        self.forget()

    def forget(self) -> None:
        """The next pose needs two frames again."""
        self.in_a_row = 0  # refused frames since the last good one
        self._good: tuple[np.ndarray, float] | None = None
        self._candidate: tuple[np.ndarray, float] | None = None
        self._recent: deque[tuple[float, np.ndarray, bool, bytes]] = deque(maxlen=STEADY_FRAMES)

    def _near(self, q: np.ndarray, now: float, other: tuple[np.ndarray, float] | None, commanded: bool) -> bool:
        if other is None:
            return False
        speed = np.minimum(self.speed, COMMANDED_SPEED) if commanded else self.speed
        # one period more than the clock says: frames wait in the adapter and are read a little late
        return bool(np.all(np.abs(q - other[0]) <= speed * (now - other[1] + PERIOD) + NOISE))

    def accept(self, fb: Feedback, data: bytes, now: float, *, commanded: bool, jump: bool) -> bool:
        """True if the frame can be believed.

        `commanded`: the driver sends targets, so the arm is slow and the end of the frame has to be the known one.
        `jump`: a new place is believed as soon as two frames in a row show it. Never while the driver sends targets.
        """
        q = fb.position[:6]
        possible = bool(np.all(np.isfinite(q)) and np.all(q >= self.low) and np.all(q <= self.high))
        possible = possible and (fb.footer_ok or not commanded)
        good = possible and self._near(q, now, self._good, commanded)
        if not good and possible and jump and self._near(q, now, self._candidate, commanded):
            good = True
            self._recent.clear()
        self._candidate = (q, now) if possible else None
        if good:
            self._good, self.in_a_row = (q, now), 0
            self._recent.append((now, q, fb.footer_ok, data))
            return True
        self._recent.clear()
        if self._good is not None or not possible:
            self.refused += 1
            self.in_a_row += 1
        return False

    def steady(self, now: float, *, alive: bool = False) -> bool:
        """The last frames came one after the other, agree, and end as they should.

        `alive`: they also differ, the newest ones too. A real measurement has noise, a released arm repeats itself.
        """
        if len(self._recent) < STEADY_FRAMES or now - self._recent[0][0] > STEADY_AGE:
            return False
        q = np.array([r[1] for r in self._recent])
        data = [r[3] for r in self._recent]
        if alive and (len(set(data)) < 3 or len(set(data[-NEWEST:])) < 2):
            return False
        return bool(np.all(np.ptp(q, axis=0) <= STEADY_SPREAD) and all(r[2] for r in self._recent))
