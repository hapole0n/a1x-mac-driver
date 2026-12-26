"""Straight lines between joint angles with limited speed, acceleration and jerk."""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np


def _phases(length: float, v: float, a: float, j: float) -> tuple[float, float, float]:
    """Times of the seven-phase profile: jerk phase, constant acceleration, constant speed."""

    def ramp(top: float) -> tuple[float, float]:
        tj = min(a / j, np.sqrt(top / j))
        return tj, max(0.0, top / (j * tj) - tj)

    tj, ta = ramp(v)
    way = v * (2 * tj + ta)  # for speeding up and slowing down together
    if way <= length:
        return tj, ta, (length - way) / v
    low, high = 0.0, v  # the top speed is not reached: look for the one that fits
    for _ in range(60):
        mid = (low + high) / 2
        tj, ta = ramp(mid)
        if mid * (2 * tj + ta) > length:
            high = mid
        else:
            low = mid
    tj, ta = ramp(max(low, 1e-12))
    return tj, ta, 0.0


@dataclass(frozen=True)
class Trajectory:
    """A move from `start` to `goal`. All joints begin and end together, the slowest one decides about the time."""

    start: np.ndarray
    goal: np.ndarray
    duration: float
    _jerk: float
    _times: tuple[float, ...]

    @staticmethod
    def plan(start: np.ndarray, goal: np.ndarray, speed: float, acceleration: float, jerk: float) -> Trajectory:
        """The fastest move in which no joint is above the three limits."""
        start, goal = np.array(start, float), np.array(goal, float)
        longest = float(np.abs(goal - start).max())
        if longest < 1e-9:
            return Trajectory(start, goal, 0.0, 0.0, (0.0,) * 7)
        v, a, j = speed / longest, acceleration / longest, jerk / longest  # limits for the path parameter 0..1
        tj, ta, tv = _phases(1.0, v, a, j)
        times = (tj, ta, tj, tv, tj, ta, tj)
        return Trajectory(start, goal, sum(times), j, times)

    def progress(self, t: float) -> tuple[float, float]:
        """Path parameter 0 to 1 and its speed at time `t`."""
        if self.duration == 0.0 or t >= self.duration:
            return 1.0, 0.0
        s = v = a = 0.0
        t = max(0.0, t)
        for dt, sign in zip(self._times, (1, 0, -1, 0, -1, 0, 1), strict=True):
            h = min(t, dt)
            j = sign * self._jerk
            s += v * h + a * h * h / 2 + j * h**3 / 6
            v += a * h + j * h * h / 2
            a += j * h
            t -= h
            if t <= 0.0:
                break
        return min(1.0, max(0.0, s)), max(0.0, v)

    def at(self, t: float) -> np.ndarray:
        """Joint angles at time `t`."""
        return self.start + self.progress(t)[0] * (self.goal - self.start)


class Throttle:
    """Runs the time of a trajectory between stop (0) and normal (1) with smooth ramps.

    Soft start, soft stop and the dead man's switch all work through this one number, so the arm stays on its planned
    line while it slows down.
    """

    def __init__(self, ramp_time: float) -> None:
        self.ramp_time = ramp_time
        self._x = 0.0

    @property
    def rate(self) -> float:
        """Present speed of the time, 0 to 1."""
        return self._x * self._x * (3.0 - 2.0 * self._x)

    def advance(self, dt: float, go: bool) -> float:
        """Moves the ramp by `dt` and returns by how much the time of the trajectory goes on."""
        before = self.rate
        self._x = min(1.0, max(0.0, self._x + (dt if go else -dt) / self.ramp_time))
        return dt * (before + self.rate) / 2.0

    def reset(self) -> None:
        """Back to stop, without a ramp."""
        self._x = 0.0
