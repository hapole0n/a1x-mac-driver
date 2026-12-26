"""The session in real time: what happens to a program that waits when something ends."""

import threading
import time

import numpy as np
import pytest

from a1x import protocol as p
from a1x.limits import SafetyConfig
from a1x.log import read
from a1x.session import Session
from a1x.state import Reason, State, StateError

FAR = [40, 40, -60, 20, 0, 0]


def result_of(action, limit=20.0):
    """Runs `action` in a thread, so that a call that never returns is a failed test and not a test that hangs."""
    result = []

    def run():
        try:
            result.append(action())
        except Exception as e:
            result.append(e)

    t = threading.Thread(target=run, daemon=True)
    t.start()
    t.join(limit)
    assert result, "it never came back"
    return result[0]


@pytest.fixture
def arm():
    with Session("sim", SafetyConfig(max_speed=0.5)) as s:
        s.enable(i_understand_the_risk=True)
        yield s


@pytest.mark.parametrize("call", ["move", "grip"])
def test_a_call_ends_with_an_error_when_the_loop_dies(call):
    s = Session("sim")
    with s:
        s.enable(i_understand_the_risk=True)

        def broken(now):
            raise ZeroDivisionError("a mistake in the code")

        def hold():
            s.driver.step = broken
            return True

        answer = result_of(lambda: s.move(FAR, hold) if call == "move" else s.grip(0.0, hold))
        assert isinstance(answer, RuntimeError) and "a mistake in the code" in str(answer)
        assert s.driver.state is State.FAULT and s.driver.fault.reason is Reason.LOOP
        assert s.driver.transport.read_only


@pytest.mark.parametrize("file", ["_bus", "_events"])
def test_a_full_disk_stops_a_move_with_a_reason(tmp_path, file):
    class Full:
        def write(self, text):
            raise OSError(28, "No space left on device")

        def close(self):
            pass

    with Session("sim", folder=tmp_path / "s") as s:
        s.enable(i_understand_the_risk=True)

        def hold():
            setattr(s.recorder, file, Full())
            return file == "_bus" or s.driver.joints.position[0] < 0.05  # the second one needs a new event

        def run():
            s.move(FAR, hold)
            s.driver.disable()
            s.wait(lambda: s.driver.fault is not None, 3.0)
            return s.driver.fault

        fault = result_of(run)
        assert fault.reason is Reason.RECORDING and "No space left" in str(fault)
        assert s._thread.is_alive()


def test_leaving_the_session_in_the_middle_of_a_move_stops_softly(tmp_path):
    class OverError(Exception):
        pass

    with pytest.raises(OverError), Session("sim", SafetyConfig(max_speed=0.5), tmp_path / "s") as s:
        s.enable(i_understand_the_risk=True)

        def hold():
            if s.driver.joints.position[0] > 0.25:
                raise OverError
            return True

        s.move(FAR, hold)
    sent = [p.decode_command(f.data)[0, 0] for _, way, f in read(tmp_path / "s" / "bus.log") if way == "T"]
    speed = np.diff(sent) / 0.005
    assert speed.max() > 0.25
    assert abs(speed[-1]) < 0.05  # it stood still before the driver went quiet
    assert np.abs(np.diff(speed)).max() < 0.1  # and there was no jerk on the way: two counts of the bus are 0.09
    assert "monitoring" in (tmp_path / "s" / "events.txt").read_text().splitlines()[-1]


def test_grip_needs_hold_and_gives_up_without_it(arm):
    with pytest.raises(TypeError):
        arm.grip(0.0)
    before = arm.simulated.gripper
    assert result_of(lambda: arm.grip(0.0, hold=lambda: False)) is False
    assert arm.simulated.gripper == before
    assert result_of(lambda: arm.grip(0.0, hold=lambda: True)) is True
    assert arm.simulated.gripper == pytest.approx(0.04, abs=0.06)
    assert arm.driver.state is State.ENABLED


def test_a_slow_answer_of_the_switch_does_not_stop_the_loop(arm):
    slow = threading.Event()

    def hold():
        slow.wait(0.4)
        return True

    before = arm.steps
    arm._while_held(lambda: arm.steps < before + 60, hold)
    assert arm.driver.fault is None


def test_a_switch_that_answers_late_does_not_move_the_arm(arm):
    """`hold` says yes, but the question is 0.4 s old by then."""

    def hold():
        time.sleep(0.4)
        return True

    before = arm.simulated.q.copy()
    assert result_of(lambda: arm.move(FAR, hold)) is False
    assert np.rad2deg(np.abs(arm.simulated.q - before).max()) < 0.1


def test_cancel_while_the_arm_is_being_woken():
    """In every stage the program gets its error, the driver is quiet, and the motors are not left loose."""
    for stage in ("wake", "hold", "clear"):
        with Session("sim") as s:
            s.listen()
            s.simulated.release()
            s.wait(lambda: False, 1.5)

            def cancel(s=s, stage=stage):
                return s.driver._recovery is not None and s.driver._recovery.stage == stage

            with pytest.raises(StateError, match="stopped before"):
                s.enable(i_understand_the_risk=True, recover=True, cancel=cancel)
            assert s.driver.state is State.MONITORING
            assert s.driver.transport.read_only
            s.wait(lambda: False, 0.05)  # the last frame is still on its way
            assert s.simulated.deaf is (stage != "clear")
