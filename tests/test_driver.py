"""The driver against the simulated arm. Every time in here is simulated time, so the tests are exact and repeatable."""

import numpy as np
import pytest

from a1x import protocol as p
from a1x.driver import Driver
from a1x.limits import GateError, SafetyConfig
from a1x.sim import Rig, SimConfig
from a1x.state import Reason, State, StateError
from a1x.transport import Frame, TransportError, open_transport

GOAL = np.deg2rad([30.0, 60.0, -80.0, 40.0, 20.0, -30.0])
AIR = np.deg2rad([0.0, 40.0, -60.0, 20.0, 0.0, 0.0])


def sent_by_driver(rig):
    """A second listener on the bus, sees what really leaves."""
    ear = open_transport(rig.driver.transport.name)

    def read():
        frames = []
        while (f := ear.receive()) is not None:
            if f.id in p.HOST_IDS:
                frames.append(f)
        return frames

    return read


# listening --------------------------------------------------------------------


def test_listening_sends_nothing():
    with Rig() as rig:
        ear = sent_by_driver(rig)
        rig.driver.connect()
        assert rig.driver.state is State.IDLE
        rig.run(2.0)
        assert rig.driver.state is State.MONITORING
        assert ear() == []
        assert rig.driver.transport.read_only
        assert np.allclose(rig.driver.joints.position, rig.arm.q, atol=2e-3)
        assert rig.driver.status[0] == p.StatusBit.COMMAND_TIMEOUT


def test_listening_notices_that_the_arm_goes_and_comes_back():
    with Rig() as rig:
        rig.driver.connect()
        rig.run(0.5)
        rig.arm.plugged = False
        rig.run(0.2)
        assert rig.driver.state is State.IDLE and rig.driver.fault is None
        rig.arm.plugged = True
        rig.run(0.2)
        assert rig.driver.state is State.MONITORING


# enabling ---------------------------------------------------------------------


def test_enable_needs_the_words_and_a_listening_driver():
    with Rig() as rig:
        with pytest.raises(StateError, match="monitoring"):
            rig.driver.enable(i_understand_the_risk=True)
        rig.driver.connect()
        rig.run(0.5)
        with pytest.raises(StateError, match="i_understand_the_risk"):
            rig.driver.enable()
        with pytest.raises(StateError, match="not ready"):
            rig.driver.move(GOAL)
        assert rig.driver.sent == 0


def test_enable_holds_the_pose_and_waits_for_the_arm():
    with Rig(q=AIR) as rig:
        rig.driver.connect()
        rig.run(0.2)
        before = rig.arm.q.copy()
        rig.driver.enable(i_understand_the_risk=True)
        rig.run(0.1)
        assert not rig.driver.ready
        with pytest.raises(StateError, match="not ready"):
            rig.driver.move(GOAL)
        assert rig.run(2.0, lambda: rig.driver.ready)
        assert np.rad2deg(np.abs(rig.arm.q - before).max()) < 0.1


def test_enable_refuses_a_moving_arm():
    with Rig(q=AIR) as rig:
        rig.driver.connect()
        rig.run(0.2)
        rig.arm.engaged = False  # it falls
        rig.run(0.1)
        with pytest.raises(StateError, match="moving"):
            rig.driver.enable(i_understand_the_risk=True)


def test_enable_refuses_a_second_program():
    with Rig(q=AIR) as rig:
        other = open_transport(rig.driver.transport.name)
        other.read_only = False
        rig.driver.connect()
        rig.run(0.2)
        other.send(Frame(p.FrameId.JOINT_COMMAND, p.encode_joints(AIR)))
        rig.run(0.05)
        with pytest.raises(StateError, match="another program"):
            rig.driver.enable(i_understand_the_risk=True)


def test_a_deaf_arm_is_noticed_before_anything_moves():
    with Rig(q=AIR) as rig:
        rig.arm.deaf = True
        rig.driver.connect()
        rig.run(0.5)
        rig.driver.enable(i_understand_the_risk=True)
        rig.run(4.0)
        assert rig.driver.fault.reason is Reason.DEAF
        assert rig.driver.transport.read_only


def test_a_released_arm_needs_recover():
    with Rig() as rig:
        rig.arm.release()
        rig.driver.connect()
        rig.run(1.5)
        with pytest.raises(StateError, match="recover"):
            rig.driver.enable(i_understand_the_risk=True)
        ear = sent_by_driver(rig)
        rig.driver.enable(i_understand_the_risk=True, recover=True)
        assert rig.run(5.0, lambda: rig.driver.ready)
        frames = ear()
        codes = [(i, f.data[0]) for i, f in enumerate(frames) if f.id == p.FrameId.FUNCTION]
        assert [c for _, c in codes] == [1, 5, 6]
        assert codes[0][0] > 10  # setpoints were already running
        assert rig.go(rig.driver.target + np.deg2rad([5, 10, -10, 0, 0, 0]))


# moving -----------------------------------------------------------------------


def test_a_move_ends_at_the_goal(rig):
    assert rig.go(GOAL)
    rig.run(0.5)
    assert np.rad2deg(np.abs(rig.arm.q - GOAL).max()) < 0.1


def test_the_arm_never_goes_faster_than_allowed(rig):
    speeds = []
    rig.on_step = lambda: speeds.append(np.abs(rig.arm.v).max())
    assert rig.go(GOAL, speed=0.3)
    assert max(speeds) < 0.3 * 1.05
    with pytest.raises(ValueError, match="speed"):
        rig.driver.move(AIR, speed=0.51)


def test_bad_goals_are_refused_before_the_first_step(rig):
    here = rig.driver.target
    for goal, word in ((GOAL + [3, 0, 0, 0, 0, 0], "J1"), (np.full(6, np.nan), "finite")):
        with pytest.raises(GateError, match=word):
            rig.driver.move(goal)
    with pytest.raises(GateError, match="table"):
        rig.driver.move(np.deg2rad([0.0, 120.0, -5.0, 0.0, 0.0, 0.0]))
    assert rig.driver.state is State.ENABLED and not rig.driver.moving
    assert np.array_equal(rig.driver.target, here)


def test_without_the_switch_nothing_moves(rig):
    rig.pressing = False
    rig.run(0.5)
    before = rig.arm.q.copy()
    rig.driver.move(GOAL)
    rig.run(2.0)
    assert np.rad2deg(np.abs(rig.arm.q - before).max()) < 0.1
    rig.pressing = True
    assert rig.run(10.0, lambda: not rig.driver.moving)
    assert np.rad2deg(np.abs(rig.arm.q - GOAL).max()) < 1.5


def test_letting_go_of_the_switch_stops_softly_on_the_line(rig):
    start = rig.driver.target
    plan = rig.driver.move(GOAL)
    rig.run(1.5)
    rig.pressing = False
    released = rig.now
    path = []
    rig.on_step = lambda: path.append((rig.now, rig.driver.target))
    rig.run(1.0)
    q = np.array([x for _, x in path])
    v = np.abs(np.diff(q, axis=0)).max(axis=1) / 0.005
    c = rig.driver.config
    still = next(t for (t, _), s in zip(path[1:], v, strict=False) if s == 0.0)
    assert still - released <= c.deadman_timeout + c.ramp_time + 0.011
    assert np.abs(np.diff(v)).max() / 0.005 < 4.0  # rad/s2, no hard brake
    line = (GOAL - start) / np.linalg.norm(GOAL - start)
    off = (q[-1] - start) - line * ((q[-1] - start) @ line)
    assert np.abs(off).max() < 1e-9
    assert rig.driver.moving and plan.duration > 0  # paused, not forgotten


def test_stop_forgets_the_move(rig):
    rig.driver.move(GOAL)
    rig.run(1.0)
    rig.driver.stop()
    assert rig.run(0.5, lambda: not rig.driver.moving)
    here = rig.driver.target
    rig.run(1.0)
    assert np.array_equal(rig.driver.target, here)
    assert rig.driver.state is State.ENABLED
    assert rig.go(GOAL)


def test_disable_in_the_middle_of_a_move_goes_quiet_and_the_arm_stays(rig):
    ear = sent_by_driver(rig)
    rig.driver.move(GOAL)
    rig.run(1.0)
    rig.driver.disable()
    assert rig.run(1.0, lambda: rig.driver.state is State.MONITORING)
    ear()
    here = rig.arm.q.copy()
    rig.run(1.0)
    assert ear() == []
    assert np.rad2deg(np.abs(rig.arm.q - here).max()) < 0.2


# the gripper --------------------------------------------------------------------


def test_gripper_opens_closes_and_holds(rig):
    rig.driver.grip(1.0)
    rig.run(3.0)
    assert rig.arm.gripper == pytest.approx(-1.95, abs=0.01)
    rig.driver.grip(0.0)
    rig.run(3.0)
    assert rig.arm.gripper == pytest.approx(0.039, abs=0.01)
    assert abs(rig.arm.gripper_effort) < 0.3
    rig.driver.grip(1.0)
    rig.run(3.0)
    rig.arm.object_at = -0.8
    rig.driver.grip(0.0)
    rig.run(3.0)
    assert rig.driver.gripper_holds
    assert 1.0 < rig.arm.gripper_effort < 2.5  # it presses, but not with everything it has


def test_gripper_fault_stops_only_the_gripper(rig):
    rig.driver.grip(1.0)
    rig.run(0.5)
    rig.arm.gripper_fault = True
    rig.run(1.5)
    assert rig.driver.state is State.ENABLED
    assert any("gripper" in w for w in rig.driver.warnings)
    with pytest.raises(StateError, match="gripper"):
        rig.driver.grip(0.0)


# faults -------------------------------------------------------------------------


@pytest.mark.parametrize("at", [0.05, 0.4, 1.0, 1.7, 2.3])
def test_pulled_cable(rig, at):
    ear = sent_by_driver(rig)
    rig.driver.move(GOAL)
    rig.run(at)
    rig.arm.plugged = False
    pulled, there = rig.now, rig.arm.q.copy()
    assert rig.run(0.2, lambda: rig.driver.state is State.FAULT)
    assert rig.driver.fault.reason is Reason.FEEDBACK_LOST
    assert rig.driver.fault.time - pulled <= 0.061
    ear()
    rig.run(1.0)
    assert ear() == []
    assert np.rad2deg(np.abs(rig.arm.q - there).max()) < 1.5
    # plugged in again: nothing goes on by itself
    rig.arm.plugged = True
    here = rig.arm.q.copy()
    rig.run(1.0)
    assert rig.driver.state is State.FAULT and ear() == []
    rig.driver.reset()
    rig.run(0.5)
    assert rig.driver.state is State.MONITORING and not rig.driver.moving
    assert np.rad2deg(np.abs(rig.arm.q - here).max()) < 0.2


@pytest.mark.parametrize(("joint", "reasons"), [(1, {Reason.OVERLOAD}), (5, {Reason.STUCK})])
def test_stuck_joint(rig, joint, reasons):
    rig.driver.move(GOAL)
    rig.run(1.0)
    rig.arm.stuck = {joint}
    assert rig.run(5.0, lambda: rig.driver.state is State.FAULT)
    assert rig.driver.fault.reason in reasons
    assert f"J{joint + 1}" in str(rig.driver.fault)
    rig.run(1.5)
    assert np.abs(rig.arm.torque[joint]) < 5.0  # the load is off
    assert rig.driver.transport.read_only


def test_power_loss(rig):
    rig.driver.move(GOAL)
    rig.run(0.5)
    high = rig.driver.gate.height(rig.arm.q)
    rig.arm.powered = False
    rig.run(0.3)
    assert rig.driver.fault.reason is Reason.FEEDBACK_LOST
    rig.run(2.0)
    assert rig.driver.gate.height(rig.arm.q) < high  # no brakes: the simulated arm falls as the real one would


def test_a_second_program_during_a_move(rig):
    other = open_transport(rig.driver.transport.name)
    other.read_only = False
    rig.driver.move(GOAL)
    rig.run(0.5)
    other.send(Frame(p.FrameId.JOINT_COMMAND, p.encode_joints(AIR)))
    rig.run(0.01)
    assert rig.driver.fault.reason is Reason.OTHER_WRITER
    assert rig.driver.transport.read_only


def test_the_arm_reports_an_error(rig):
    rig.arm.disconnected = True
    rig.run(1.2)
    assert rig.driver.fault.reason is Reason.STATUS
    assert "disconnect" in str(rig.driver.fault)


def test_frozen_angles(rig):
    rig.arm._frozen = rig.arm._feedback()
    rig.run(1.5)
    assert rig.driver.fault.reason is Reason.FEEDBACK_FROZEN


def test_control_loop_that_stood_still(rig):
    rig.driver.move(GOAL)
    rig.run(1.0)
    before = rig.driver.sent
    rig.now += 0.2  # the computer slept
    rig.driver.step(rig.now)
    assert rig.driver.fault.reason is Reason.STALL
    assert rig.driver.sent == before


def test_adapter_pulled_out_of_the_computer(rig):
    def broken(frame):
        raise TransportError("device not configured")

    rig.driver.transport.send = broken
    rig.run(0.01)
    assert rig.driver.fault.reason is Reason.BUS


@pytest.mark.parametrize("loss", [0.02, 0.1, 0.2])
def test_lost_frames_do_not_disturb_a_move(loss):
    with Rig(SafetyConfig(max_speed=0.5), SimConfig(seed=7), q=AIR) as rig:
        rig.start()
        rig.arm.loss = loss
        assert rig.go(GOAL)
        rig.run(0.3)
        assert np.rad2deg(np.abs(rig.arm.q - GOAL).max()) < 0.2


def test_a_wrong_number_in_a_trajectory_does_not_reach_the_bus(rig):
    ear = sent_by_driver(rig)
    plan = rig.driver.move(GOAL)
    rig.run(1.0)
    last = rig.driver.target

    class Broken:
        duration = plan.duration

        @staticmethod
        def at(t):
            return plan.at(t) + [0.2, 0, 0, 0, 0, 0]

    rig.driver._move = Broken()
    rig.run(1.5)
    assert rig.driver.fault.reason is Reason.GATE
    targets = np.array([p.decode_command(f.data)[:, 0] for f in ear()])
    assert np.abs(targets - last).max() < np.deg2rad(20)
    assert np.abs(np.diff(targets, axis=0)).max() < 1.25 * 0.5 * 0.005 + 1e-3


def test_reset_only_after_a_fault(rig):
    with pytest.raises(StateError, match="no fault"):
        rig.driver.reset()


def test_unreadable_frames_are_counted():
    a, b = open_transport("virtual:unreadable"), open_transport("virtual:unreadable")
    a.read_only = False
    driver = Driver(b)
    driver.connect()
    a.send(Frame(p.FrameId.FEEDBACK, bytes(32)))
    driver.step(0.0)
    assert driver.unreadable == 1 and driver.state is State.IDLE
    a.close()
    driver.close()
