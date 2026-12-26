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


def test_the_heartbeat_of_the_vendors_program_is_a_second_program():
    with Rig(q=AIR) as rig:
        other = open_transport(rig.driver.transport.name)
        other.read_only = False
        heartbeat = Frame(p.FrameId.HEARTBEAT, b"\x01", fd=False)
        rig.start()
        other.send(heartbeat)
        rig.run(0.01)
        assert rig.driver.fault.reason is Reason.OTHER_WRITER
        rig.driver.reset()
        for _ in range(4):  # twice a second and nothing else
            other.send(heartbeat)
            rig.run(0.5)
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
        assert codes[0][0] == 0  # no target before the first living angles
        assert codes[1][0] > 10  # targets were already running when the motors let go
        assert rig.go(rig.driver.target + np.deg2rad([5, 10, -10, 0, 0, 0]))


@pytest.mark.parametrize("wait", [0.02, 0.03, 0.05, 0.3, 0.7, 0.95])
def test_an_arm_that_was_released_a_moment_ago_is_not_enabled(wait):
    """It falls, but reports the pose from before for ever. That is noticed before the whole second is over."""
    with Rig(q=AIR) as rig:
        rig.driver.connect()
        rig.run(0.5)
        rig.arm.release()
        rig.run(wait)
        with pytest.raises(StateError, match="repeats the same frame"):
            rig.driver.enable(i_understand_the_risk=True)
        assert rig.driver.sent == 0 and rig.driver.transport.read_only


def test_waking_an_arm_that_has_fallen_does_not_throw_it():
    with Rig(q=AIR) as rig:
        rig.driver.connect()
        rig.run(0.3)
        rig.arm.release()
        rig.run(6.0)
        lies = rig.arm.q.copy()
        old = np.rad2deg(np.abs(rig.driver.joints.position - lies).max())
        assert old > 50  # it reports the pose from which it fell
        ear, moved, speed = sent_by_driver(rig), [], []
        rig.on_step = lambda: (moved.append(np.abs(rig.arm.q - lies).max()), speed.append(np.abs(rig.arm.v).max()))
        rig.driver.enable(i_understand_the_risk=True, recover=True)
        assert rig.run(5.0, lambda: rig.driver.ready)
        assert np.rad2deg(max(moved)) < 2.0
        assert np.rad2deg(max(speed)) < 20.0
        targets = np.array([p.decode_command(f.data)[:, 0] for f in ear() if f.id == p.FrameId.JOINT_COMMAND])
        assert np.rad2deg(np.abs(targets - lies).max()) < 2.0


@pytest.mark.parametrize("wake", ["dead", "elsewhere"])
def test_waking_gives_up_if_the_arm_does_not_answer_as_expected(wake):
    with Rig(q=AIR) as rig:
        rig.driver.connect()
        rig.run(0.3)
        rig.arm.release()
        rig.run(3.0)
        rig.driver.enable(i_understand_the_risk=True, recover=True)
        ear = sent_by_driver(rig)
        if wake == "dead":  # the old angles go on after code 1
            frozen = rig.arm._frozen
            rig.on_step = lambda: setattr(rig.arm, "_frozen", frozen)
        else:  # something pushes the arm away from its target
            assert rig.run(2.0, lambda: rig.driver.target is not None)
            rig.on_step = lambda: rig.arm.q.__setitem__(3, rig.arm.q[3] - 0.0015)
        assert rig.run(5.0, lambda: rig.driver.fault is not None)
        assert rig.driver.fault.reason is Reason.RECOVERY
        codes = [f.data[0] for f in ear() if f.id == p.FrameId.FUNCTION]
        assert codes == [1]  # the motors were not told to let go
        assert rig.driver.transport.read_only


@pytest.mark.parametrize("ask", ["stop", "disable"])
@pytest.mark.parametrize(
    ("stage", "before", "after"),
    [("begin", [], []), ("wake", [1], []), ("hold", [1], []), ("clear", [1, 5], [6]), ("again", [1, 5, 6], [])],
)
def test_stop_and_disable_end_the_waking(ask, stage, before, after):
    """No further code leaves. Only after code 5, when the motors are loose, code 6 has to follow."""
    with Rig(q=AIR) as rig:
        rig.driver.connect()
        rig.run(0.3)
        rig.arm.release()
        rig.run(6.0)
        lies, ear = rig.arm.q.copy(), sent_by_driver(rig)
        rig.driver.enable(i_understand_the_risk=True, recover=True)
        assert rig.driver._recovery.stage == "begin"
        assert stage == "begin" or rig.run(5.0, lambda: rig.driver._recovery.stage == stage)

        def codes():
            return [f.data[0] for f in ear() if f.id == p.FrameId.FUNCTION]

        assert codes() == before
        getattr(rig.driver, ask)()
        assert not rig.driver.ready
        assert rig.run(1.0, lambda: rig.driver.state is State.MONITORING)
        assert rig.driver.transport.read_only
        rig.run(2.0)
        assert codes() == after
        assert rig.driver.fault is None and rig.driver.state is State.MONITORING
        assert np.rad2deg(np.abs(rig.arm.q - lies).max()) < 0.2
        rig.driver.enable(i_understand_the_risk=True, recover=True)  # and a new start works
        assert rig.run(5.0, lambda: rig.driver.ready)


# wrong angles -------------------------------------------------------------------

WRONG = np.deg2rad([-80.0, -20.0, -60.0, -60.0, -60.0, 60.0])


def wrong_frame(q, footer=True):
    data = p.encode_feedback(np.append(q, -1.0), np.zeros(7), np.zeros(7))
    return Frame(p.FrameId.FEEDBACK, data if footer else data[:42] + bytes(6))


def instead_of_the_real_one(rig, *frames):
    """In each step the driver reads one of these frames and not the one of the arm."""
    other = open_transport(rig.driver.transport.name)
    other.read_only = False
    for frame in frames:
        rig.arm.loss = 1.0
        other.send(frame)
        rig.step()
    rig.arm.loss = 0.0


@pytest.mark.parametrize("footer", [True, False])
@pytest.mark.parametrize("speed", [0.2, 0.5])
@pytest.mark.parametrize("wrong", [AIR + WRONG, AIR + np.deg2rad([4.0, 0, 0, 0, 0, 0]), np.full(6, 6.0)])
def test_one_wrong_frame_never_moves_the_arm(footer, speed, wrong):
    with Rig(SafetyConfig(max_speed=speed), q=AIR) as rig:
        rig.start()
        rig.driver.move(GOAL)
        rig.run(1.5)
        rig.pressing = False
        rig.run(1.0)
        there, target = rig.arm.q.copy(), rig.driver.target
        instead_of_the_real_one(rig, wrong_frame(wrong, footer))
        rig.run(1.5)
        assert rig.driver.fault is None
        assert np.array_equal(rig.driver.target, target)
        assert np.rad2deg(np.abs(rig.arm.q - there).max()) < 0.1
        assert rig.driver.tracker.refused == 1


def test_right_angles_with_another_end_are_not_believed_while_targets_are_sent(rig):
    instead_of_the_real_one(rig, wrong_frame(rig.arm.q, footer=False))
    assert rig.driver.tracker.refused == 1


def test_several_wrong_frames_stop_the_driver_and_it_does_not_follow_them(rig):
    ear = sent_by_driver(rig)
    rig.driver.move(GOAL)
    rig.run(1.0)
    there, _ = rig.arm.q.copy(), ear()
    instead_of_the_real_one(rig, *[wrong_frame(AIR + WRONG)] * 5)
    assert rig.driver.fault.reason is Reason.FEEDBACK_WRONG
    assert rig.driver.transport.read_only
    assert sum(f.id == p.FrameId.JOINT_COMMAND for f in ear()) <= 2
    rig.run(1.5)
    assert ear() == []
    assert np.rad2deg(np.abs(rig.arm.q - there).max()) < 1.5


def test_wrong_frames_while_the_load_is_taken_off(rig):
    rig.driver.move(GOAL)
    rig.run(1.0)
    rig.arm.stuck = {5}
    assert rig.run(5.0, lambda: rig.driver.state is State.FAULT)
    there = rig.arm.q.copy()
    instead_of_the_real_one(rig, wrong_frame(AIR + WRONG))
    rig.run(1.5)
    assert np.rad2deg(np.abs(rig.arm.q - there).max()) < 5.0
    assert np.abs(rig.arm.torque[5]) < 1.0


def test_taking_the_load_off_follows_the_arm_and_not_one_old_sample(rig):
    rig.driver.move(GOAL)
    rig.run(1.0)
    rig.arm.stuck = {0}
    assert rig.run(5.0, lambda: rig.driver.state is State.FAULT)
    last = rig.driver.target
    for _ in range(100):  # somebody pushes the stuck joint by up to 5 deg, until the load is off
        if rig.driver.target is None:
            break
        rig.arm.q[0] -= np.deg2rad(0.05)
        rig.step()
        last = rig.driver.target if rig.driver.target is not None else last
    assert rig.driver.transport.read_only
    assert np.rad2deg(abs(last[0] - rig.arm.q[0])) < 1.0


@pytest.mark.parametrize("speed", [0.2, 0.5])
@pytest.mark.parametrize("drift", [-2.0, -0.3, 0.1, 0.3, 0.5, 2.0])
def test_a_drifting_angle_does_not_lead_the_arm_away(speed, drift):
    """The angle of J2 runs away while the arm stands still. Every single frame looks possible."""
    with Rig(SafetyConfig(max_speed=speed), q=AIR) as rig:
        rig.start()
        rig.pressing = False
        rig.run(0.3)
        there, begin, feedback = rig.arm.q.copy(), rig.now, rig.arm._feedback

        def wrong():
            q = rig.arm.q
            rig.arm.q = q + np.array([0.0, drift * (rig.now - begin), 0.0, 0.0, 0.0, 0.0])
            frame = feedback()
            rig.arm.q = q
            return frame

        rig.arm._feedback = wrong
        rig.run(3.0)
        assert rig.driver.fault.reason in (Reason.STUCK, Reason.GATE)
        assert rig.driver.transport.read_only
        assert np.rad2deg(np.abs(rig.arm.q - there).max()) < 5.0


def test_a_heavy_load_is_held_and_not_lowered():
    """The arm sags under it. A target that follows the measured angle would let it down further and further."""
    q = np.deg2rad([0.0, 60.0, -60.0, 20.0, 0.0, 0.0])
    with Rig(SafetyConfig(max_speed=0.5), q=q) as rig:
        rig.start()
        rig.arm.config.payload = 4.0
        rig.run(3.0)
        assert rig.driver.fault.reason is Reason.OVERLOAD
        assert np.rad2deg(abs(rig.arm.q[2] - q[2])) < 6.0  # it was 21.6 while the target followed


def test_the_driver_goes_quiet_when_the_load_is_off(rig):
    rig.driver.move(GOAL)
    rig.run(1.0)
    rig.arm.stuck = {0}
    assert rig.run(5.0, lambda: rig.driver.state is State.FAULT)
    begin = rig.now
    assert rig.run(1.0, lambda: rig.driver.target is None)
    assert rig.now - begin < 0.5  # and not after the whole second
    assert np.abs(rig.arm.torque[0]) < 5.0


def test_enable_directly_after_a_wrong_frame_is_refused():
    with Rig(q=AIR) as rig:
        rig.driver.connect()
        rig.run(0.5)
        instead_of_the_real_one(rig, wrong_frame(AIR + np.deg2rad([60.0, 20.0, -20.0, 0, 0, 0])))
        with pytest.raises(StateError, match="do not agree"):
            rig.driver.enable(i_understand_the_risk=True)
        rig.run(0.02)
        with pytest.raises(StateError, match="do not agree"):  # four good ones are not enough
            rig.driver.enable(i_understand_the_risk=True)
        rig.run(0.05)
        rig.driver.enable(i_understand_the_risk=True)
        rig.run(2.0)
        assert np.rad2deg(np.abs(rig.arm.q - AIR).max()) < 0.2


def test_the_first_pose_needs_two_frames_and_another_firmware_is_not_enabled():
    a, b = open_transport("virtual:first-pose"), open_transport("virtual:first-pose")
    a.read_only = False
    driver = Driver(b)
    driver.connect()
    for i, (q, state) in enumerate([(AIR + WRONG, State.IDLE), (AIR, State.IDLE), (AIR, State.MONITORING)]):
        a.send(wrong_frame(q, footer=False))
        driver.step(0.005 * i)
        assert driver.state is state
    for i in range(3, 30):
        a.send(wrong_frame(AIR + 0.0003 * (i % 2), footer=False))
        driver.step(0.005 * i)
    assert np.allclose(driver.joints.position, AIR, atol=1e-3)
    with pytest.raises(StateError, match="unknown end"):
        driver.enable(i_understand_the_risk=True)
    a.close()
    driver.close()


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


def test_gripper_needs_the_switch(rig):
    ear = sent_by_driver(rig)
    before = rig.arm.gripper
    rig.pressing = False
    rig.run(0.5)
    rig.driver.grip(0.0)
    rig.run(1.0)
    assert rig.arm.gripper == before and rig.driver.gripper_moving
    assert not any(f.id == p.FrameId.GRIPPER_COMMAND for f in ear())  # the first frame alone would open it
    rig.pressing = True
    rig.run(0.6)
    rig.pressing = False
    released, there = rig.now, rig.arm.gripper
    assert there != before
    rig.run(rig.driver.config.deadman_timeout + 0.05)
    stands = rig.arm.gripper
    assert abs(stands - there) <= rig.driver.config.gripper_speed * (rig.now - released)
    assert stands < -0.5  # it was on its way
    rig.run(1.0)
    assert rig.arm.gripper == pytest.approx(stands, abs=1e-3)
    rig.pressing = True
    rig.run(3.0)
    assert rig.arm.gripper == pytest.approx(0.039, abs=0.01)


def test_a_press_from_before_the_request_does_not_count(rig):
    before, stands = rig.arm.gripper, rig.driver.target
    rig.pressing = False  # held until now, so the switch would be fresh for another 250 ms
    rig.driver.grip(0.0)
    rig.driver.move(GOAL)
    rig.run(0.5)
    assert rig.arm.gripper == before
    assert np.array_equal(rig.driver.target, stands)


@pytest.mark.parametrize("ask", ["stop", "disable"])
def test_stop_and_disable_stop_the_gripper_with_the_switch_held(rig, ask):
    rig.driver.grip(1.0)
    rig.run(2.0)
    rig.driver.grip(0.0)
    rig.run(0.5)
    rig.driver.move(GOAL)
    rig.run(0.3)
    getattr(rig.driver, ask)()
    rig.run(0.03)
    there = rig.arm.gripper
    assert there < -0.5
    rig.run(1.0)
    assert rig.arm.gripper == pytest.approx(there, abs=2e-3)
    assert not rig.driver.gripper_moving


def test_a_held_object_is_not_dropped_when_the_switch_is_released(rig):
    rig.driver.grip(1.0)
    rig.run(3.0)
    rig.arm.object_at = -0.8
    rig.driver.grip(0.0)
    rig.run(3.0)
    assert rig.driver.gripper_holds
    effort = rig.arm.gripper_effort
    rig.pressing = False
    rig.run(1.0)
    assert rig.arm.gripper == pytest.approx(-0.8, abs=1e-3)
    assert rig.arm.gripper_effort == pytest.approx(effort, abs=0.05)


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


def pull_let_it_fall_and_plug_in(rig):
    """The cable is out, targets wait in the adapter, the arm falls, the cable comes back."""
    rig.driver.move(GOAL)
    rig.run(1.0)
    rig.arm.plugged = False
    rig.run(0.03)
    waiting = len(rig.adapter.waiting)
    rig.run(0.3)
    rig.arm.engaged = False
    rig.run(3.0)
    rig.arm.engaged, rig.arm.reference = True, rig.arm.q.copy()
    ear, lies = sent_by_driver(rig), rig.arm.q.copy()
    rig.arm.plugged = True
    rig.run(1.0)
    return waiting, ear(), np.rad2deg(np.abs(rig.arm.q - lies).max())


def test_targets_that_wait_in_the_adapter_are_thrown_away(rig):
    waiting, left, moved = pull_let_it_fall_and_plug_in(rig)
    assert waiting >= 5  # they did wait
    assert left == [] and moved < 0.2


def test_an_adapter_that_cannot_throw_them_away_is_named_as_a_danger(rig):
    rig.adapter.can_discard = False
    waiting, left, moved = pull_let_it_fall_and_plug_in(rig)
    assert len(left) >= waiting and moved > 10  # this is why FIRST_RUN.md says: end the program before you plug in
    assert any("cannot drop waiting frames" in w for w in rig.driver.warnings)


def test_enable_throws_old_frames_away_first():
    with Rig(q=AIR) as rig:
        rig.driver.connect()
        rig.run(0.5)
        old = Frame(p.FrameId.JOINT_COMMAND, p.encode_joints(GOAL))
        rig.adapter.waiting.append(old)
        ear = sent_by_driver(rig)
        rig.driver.enable(i_understand_the_risk=True)
        rig.run(0.5)
        assert rig.driver.state is State.ENABLED
        assert all(np.allclose(p.decode_command(f.data)[:, 0], AIR, atol=0.01) for f in ear())

        def broken():
            raise TransportError("no answer")

        rig.driver.disable()
        rig.run(0.5)
        rig.adapter.discard = broken
        with pytest.raises(StateError, match="wait in the adapter"):
            rig.driver.enable(i_understand_the_risk=True)
        assert rig.driver.transport.read_only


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


def test_a_late_step_does_not_make_a_large_one(rig):
    """The computer was busy for 40 ms: the target goes on from where it was and does not catch up."""
    rig.driver.move(np.deg2rad([90.0, 40.0, -60.0, 20.0, 0.0, 0.0]))
    rig.run(1.8)
    c = rig.driver.config
    for late in (0.007, 0.04, 0.09):
        before = rig.driver.target
        rig.now += late - 0.005
        rig.step()
        assert rig.driver.fault is None
        step = np.abs(rig.driver.target - before).max()
        assert 0.9 * c.max_speed * 0.005 < step < 1.26 * c.max_speed * 0.005
        rig.run(0.05)


def test_an_arm_that_stops_listening_in_the_middle_of_a_move(rig):
    """The move is so slow that the arm is not far behind yet: only the status word can tell."""
    rig.driver.move(GOAL, speed=0.05)
    rig.run(1.0)
    rig.arm.deaf = True
    assert rig.run(1.2, lambda: rig.driver.state is State.FAULT)
    assert rig.driver.fault.reason is Reason.STATUS
    assert "command timeout" in str(rig.driver.fault)


def test_a_recording_that_fails_stops_the_arm(rig):
    def full(now, direction, frame):
        raise OSError(28, "No space left on device")

    rig.driver.move(GOAL)
    rig.run(1.0)
    rig.driver.record = full
    ear, there = sent_by_driver(rig), rig.arm.q.copy()
    rig.run(1.0)
    assert rig.driver.fault.reason is Reason.RECORDING
    assert "No space left" in str(rig.driver.fault)
    assert ear() == [] and rig.driver.transport.read_only
    assert np.rad2deg(np.abs(rig.arm.q - there).max()) < 1.5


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
