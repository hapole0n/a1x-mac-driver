import numpy as np
import pytest
from hypothesis import given, settings
from hypothesis import strategies as st

from a1x.trajectory import Throttle, Trajectory

joint = st.floats(-3.0, 3.0)


@settings(max_examples=60, deadline=None)
@given(
    st.lists(joint, min_size=6, max_size=6),
    st.lists(joint, min_size=6, max_size=6),
    st.floats(0.02, 0.6),
    st.floats(0.1, 2.0),
    st.floats(0.5, 10.0),
)
def test_limits_hold_everywhere(start, goal, speed, acceleration, jerk):
    plan = Trajectory.plan(start, goal, speed, acceleration, jerk)
    assert np.allclose(plan.at(0.0), start)
    assert np.allclose(plan.at(plan.duration), goal)
    if plan.duration == 0.0:
        return
    dt = plan.duration / 4000
    q = np.array([plan.at(t) for t in np.arange(-3, 4004) * dt])
    v = np.diff(q, axis=0) / dt
    a = np.diff(v, axis=0) / dt
    assert np.abs(v).max() <= speed * (1 + 1e-6) + 1e-9
    assert np.abs(a).max() <= acceleration * (1 + 1e-6) + 1e-6 / dt**2 * 1e-6
    # the acceleration has no jumps: this is what a limited jerk means
    assert np.abs(np.diff(a, axis=0)).max() / dt <= jerk * 1.01 + 1e-10 / dt**3


def test_long_move_reaches_the_speed_and_short_one_does_not():
    long = Trajectory.plan(np.zeros(6), np.full(6, 1.0), 0.2, 0.6, 3.0)
    # time of a trapezoid with jerk phases: way / v + v / a + a / j
    assert long.duration == pytest.approx(1.0 / 0.2 + 0.2 / 0.6 + 0.6 / 3.0)
    short = Trajectory.plan(np.zeros(6), np.full(6, 0.001), 0.2, 0.6, 3.0)
    # jerk phases only: way = 2 j t^3, four of them
    assert short.duration == pytest.approx(4 * (0.001 / (2 * 3.0)) ** (1 / 3), rel=1e-6)


def test_throttle_starts_and_stops_softly():
    throttle, rates = Throttle(0.4), []
    for i in range(400):
        throttle.advance(0.005, 100 <= i < 200)
        rates.append(throttle.rate)
    assert rates[99] == 0.0 and rates[199] == 1.0 and rates[-1] == 0.0
    assert rates.index(1.0) - 100 == pytest.approx(80, abs=1)  # 0.4 s
    assert np.abs(np.diff(rates)).max() < 1.51 / 80  # steepest point of the ramp
