"""The driver: listens to the arm, checks it, and moves it only after `enable`.

`Driver.step(now)` does everything once and is called 200 times a second, by `a1x.session.Session` in real time or by a
test with a clock of its own. No method waits, so every reaction can be tested to the millisecond.
"""

from __future__ import annotations

from collections.abc import Callable
from dataclasses import dataclass, field

import numpy as np

from a1x import protocol as p
from a1x.kinematics import Kinematics
from a1x.limits import Gate, GateError, SafetyConfig
from a1x.model import N_JOINTS
from a1x.state import Fault, Machine, Reason, State, StateError
from a1x.trajectory import Throttle, Trajectory
from a1x.transport import Frame, Transport, TransportError

#: After these faults the arm still answers: the driver leads the target back to the measured pose and then goes quiet.
HOLD_AFTER = {Reason.STUCK, Reason.OVERLOAD, Reason.GATE}
#: A status word that was sent shortly after the first setpoint may still be the old one.
STATUS_DELAY = 0.3


@dataclass
class JointState:
    """The last angles of the arm. `time` is the clock of the driver when the frame was read."""

    position: np.ndarray = field(default_factory=lambda: np.full(N_JOINTS, np.nan))
    velocity: np.ndarray = field(default_factory=lambda: np.zeros(N_JOINTS))
    effort: np.ndarray = field(default_factory=lambda: np.zeros(N_JOINTS))
    gripper: float = np.nan
    gripper_effort: float = 0.0
    time: float = -np.inf


class Driver:
    """State machine around one arm. Listening needs nothing, moving needs `enable` and a pressed dead man's switch."""

    def __init__(
        self,
        transport: Transport,
        config: SafetyConfig | None = None,
        kinematics: Kinematics | None = None,
        record: Callable[[float, str, Frame], None] | None = None,
    ) -> None:
        self.transport = transport
        self.config = config or SafetyConfig()
        self.kinematics = kinematics or Kinematics()
        self.gate = Gate(self.config, self.kinematics)
        self.record = record
        self.joints = JointState()
        self.status: tuple[int, ...] | None = None  # comes once a second
        self.fault: Fault | None = None
        self.warnings: list[str] = []
        self.received = self.sent = self.unreadable = 0
        self._machine = Machine()
        self._now = 0.0
        self._last_step: float | None = None
        self._last_data = b""
        self._changed = -np.inf
        self._other_writer = -np.inf
        self._throttle = Throttle(self.config.ramp_time)
        self._forget_motion()

    def _forget_motion(self) -> None:
        self._target: np.ndarray | None = None
        self._move: Trajectory | None = None
        self._move_time = 0.0
        self._stopping = self._leaving = self._confirmed = False
        self._stream_since = np.inf
        self._recovery: list[tuple[float, p.Function | None]] = []
        self._pressed = -np.inf
        self._bad_since = {Reason.STUCK: np.inf, Reason.OVERLOAD: np.inf}
        self._hold: np.ndarray | None = None
        self._hold_until = -np.inf
        self._grip: float | None = None
        self._grip_goal = 0.0
        self._grip_contact = 0
        self.gripper_holds = False
        self._throttle.reset()

    # what a program can ask for ---------------------------------------------

    @property
    def state(self) -> State:
        """Present state."""
        return self._machine.state

    @property
    def target(self) -> np.ndarray | None:
        """Angles that are being sent, None if nothing is sent."""
        return None if self._target is None else self._target.copy()

    @property
    def ready(self) -> bool:
        """The arm has confirmed that it takes setpoints, a move can begin."""
        return self.state is State.ENABLED and self._confirmed and not self._leaving

    @property
    def moving(self) -> bool:
        """A move is planned and not finished. It may be paused by the dead man's switch."""
        return self._move is not None

    def connect(self) -> None:
        """Starts to listen."""
        self._machine.to(State.IDLE)

    def enable(self, *, i_understand_the_risk: bool = False, recover: bool = False) -> None:
        """Begins to send setpoints, first only the pose in which the arm stands.

        `recover` wakes an arm that was released. The motors let go for a moment while it does this: hold the arm.
        """
        if not i_understand_the_risk:
            raise StateError("the arm will use its full force: enable(i_understand_the_risk=True)")
        if self.state is not State.MONITORING:
            raise StateError(f"the driver is {self.state.value}, it has to be monitoring")
        if self._now - self._other_writer < 1.0:
            raise StateError("another program sends commands on this bus")
        if np.any(np.abs(self.joints.velocity) > self.config.settle_speed) and not recover:
            raise StateError("the arm is moving")
        if self._now - self._changed > self.config.frozen_time and not recover:
            raise StateError("the arm repeats the same frame, it was released: enable(recover=True)")
        self._forget_motion()
        self.gate.open(self.joints.position)
        self.transport.read_only = False
        self._machine.to(State.ENABLED)
        self._target = self.joints.position.copy()
        self._stream_since = self._now
        if recover:
            self._recovery = [(self._now + 0.3 * (i + 1), code) for i, code in enumerate((*p.RECOVERY, None))]

    def press(self) -> None:
        """The dead man's switch. Has to be called again and again, moves run only while it is fresh."""
        self._pressed = self._now

    def move(self, goal: np.ndarray, speed: float | None = None) -> Trajectory:
        """Plans a straight line in joint space to `goal` in rad and starts it. The whole line is checked first."""
        if not self.ready or self._target is None:
            raise StateError("the arm is not ready to move")
        if self._move is not None:
            raise StateError("a move is running")
        c = self.config
        speed = c.max_speed if speed is None else speed
        if not 0.0 < speed <= c.max_speed:
            raise ValueError(f"speed must be above 0 and at most {c.max_speed} rad/s")
        goal = np.asarray(goal, float)
        self.gate.check_pose(goal)
        plan = Trajectory.plan(self._target, goal, speed, c.max_acceleration, c.max_jerk)
        for s in np.linspace(0.0, 1.0, 2 + int(np.abs(goal - self._target).max() / 0.02)):
            self.gate.check_pose(self._target + s * (goal - self._target))
        self._move, self._move_time, self._stopping = plan, 0.0, False
        self._throttle.reset()
        return plan

    def grip(self, opening: float) -> None:
        """Moves the gripper: 0 closed, 1 open, linear in the angle of its motor. Stops by itself at an object."""
        if not self.ready:
            raise StateError("the arm is not ready")
        if not 0.0 <= opening <= 1.0:
            raise ValueError("opening is between 0 and 1")
        if self.status and self.status[6] & p.StatusBit.GRIPPER_FAULT:
            raise StateError("the gripper reports an error, only switching the arm off and on clears it")
        c = self.config
        self._grip_goal = c.gripper_closed + opening * (c.gripper_open - c.gripper_closed)
        self.gripper_holds, self._grip_contact = False, 0
        if self._grip is None:
            self._grip = float(np.clip(self.joints.gripper, c.gripper_open, c.gripper_closed))

    def stop(self) -> None:
        """Soft stop: slows down on the planned line and then holds the arm where it is."""
        self._stopping = True

    def disable(self) -> None:
        """Soft stop, then the driver goes quiet. The powered arm keeps its pose by itself."""
        if self.state is State.ENABLED:
            self._stopping = self._leaving = True

    def reset(self) -> None:
        """Leaves a fault. The driver listens again, it does not go on with the old move."""
        if self.state is not State.FAULT:
            raise StateError("there is no fault")
        self.fault = None
        self._quiet()
        self._machine.to(State.IDLE)

    def close(self) -> None:
        """Goes quiet at once and closes the bus."""
        self._quiet()
        self._machine.to(State.DISCONNECTED)
        self.transport.close()

    # one step ---------------------------------------------------------------

    def step(self, now: float) -> None:
        """Reads what has arrived, checks everything, sends the next setpoints."""
        if self.state is State.DISCONNECTED:
            return
        dt = 0.0 if self._last_step is None else now - self._last_step
        self._last_step = self._now = now
        try:
            while (frame := self.transport.receive()) is not None:
                self._read(frame)
        except TransportError as e:
            self._fail(Reason.BUS, str(e))
            return
        if self.state is State.ENABLED and dt > self.config.stall_timeout:
            self._fail(Reason.STALL, f"{dt * 1000:.0f} ms between two steps")
        self._watch()
        if self.state is State.ENABLED:
            self._drive(min(dt, 1.5 * self.gate.period))
        elif self.state is State.FAULT and self._hold is not None:
            self._relax(min(dt, 1.5 * self.gate.period))

    def _read(self, frame: Frame) -> None:
        self.received += 1
        if self.record:
            self.record(self._now, "R", frame)
        if frame.id in p.HOST_IDS:
            self._other_writer = self._now
            if self.state is State.ENABLED:
                self._fail(Reason.OTHER_WRITER, f"frame 0x{frame.id:03x} is not mine")
            return
        try:
            if frame.id == p.FrameId.FEEDBACK:
                fb = p.decode_feedback(frame.data)
                if not fb.footer_ok:
                    self._warn("the end of frame 0x052 is not the known one, the firmware may be different")
                if frame.data != self._last_data:
                    self._last_data, self._changed = frame.data, self._now
                self.joints = JointState(
                    fb.position[:6], fb.velocity[:6], fb.effort[:6], fb.position[6], fb.effort[6], self._now
                )
                if self.state is State.IDLE:
                    self._machine.to(State.MONITORING)
            elif frame.id == p.FrameId.STATUS:
                self.status = p.decode_status(frame.data)
                self._read_status(self.status)
        except p.ProtocolError as e:
            self.unreadable += 1
            self._warn(str(e))

    def _read_status(self, status: tuple[int, ...]) -> None:
        """Compares the status words with what they should be while setpoints are sent."""
        if self.state is not State.ENABLED or self._now - self._stream_since < STATUS_DELAY or self._recovery:
            return
        words = status[:N_JOINTS]
        if not any(words):
            self._confirmed = True
        elif self._confirmed or any(w & ~p.StatusBit.COMMAND_TIMEOUT for w in words):
            bad = next(i for i, w in enumerate(words) if w)
            self._fail(Reason.STATUS, f"J{bad + 1}: {p.describe_status(words[bad])}")
        if status[6] & p.StatusBit.GRIPPER_FAULT and self._grip is not None:
            self._grip = None
            self._warn("the gripper reports an error, switch the arm off and on")

    def _watch(self) -> None:
        c, now = self.config, self._now
        age = now - self.joints.time
        if self.state is State.MONITORING and age > c.feedback_timeout:
            self._machine.to(State.IDLE)
        if self.state is not State.ENABLED:
            return
        if age > c.feedback_timeout:
            self._fail(Reason.FEEDBACK_LOST, f"nothing for {age * 1000:.0f} ms")
            return
        if self._recovery:
            return
        if now - self._changed > c.frozen_time:
            self._fail(Reason.FEEDBACK_FROZEN, f"for {now - self._changed:.1f} s")
        elif not self._confirmed and now - self._stream_since > c.status_timeout:
            self._fail(Reason.DEAF, "the status words did not change after the first setpoints")
        elif self._target is not None:
            lead = np.abs(self._target - self.joints.position)
            i, j = int(lead.argmax()), int(np.abs(self.joints.effort).argmax())
            if self._lasts(Reason.STUCK, lead[i] > c.max_lead, c.stuck_time):
                self._fail(Reason.STUCK, f"J{i + 1} is {np.rad2deg(lead[i]):.1f} deg behind")
            elif self._lasts(Reason.OVERLOAD, abs(self.joints.effort[j]) > c.max_effort, c.overload_time):
                self._fail(Reason.OVERLOAD, f"J{j + 1}: {self.joints.effort[j]:.1f}")

    def _lasts(self, reason: Reason, bad: bool, limit: float) -> bool:
        self._bad_since[reason] = min(self._bad_since[reason], self._now) if bad else np.inf
        return self._now - self._bad_since[reason] >= limit

    def _drive(self, dt: float) -> None:
        assert self._target is not None
        if self._recovery:
            self._target = self._toward(self.gate.clip(self.joints.position), dt)
            when, code = self._recovery[0]
            if self._now >= when and code is None:  # the arm may have sunk a little: begin again at the pose it has now
                self._recovery.clear()
                try:
                    self.gate.open(self.joints.position)
                except GateError as e:
                    self._fail(Reason.GATE, str(e))
                    return
                self._target = self.joints.position.copy()
                self._stream_since = self._changed = self._now
            elif self._now >= when and code is not None:
                self._recovery.pop(0)
                self._send(Frame(p.FrameId.FUNCTION, p.encode_function(code), fd=False))
        elif self._move is not None:
            pressed = self._now - self._pressed <= self.config.deadman_timeout
            self._move_time += self._throttle.advance(dt, pressed and not self._stopping)
            self._target = self._move.at(self._move_time)
            if self._move_time >= self._move.duration or (self._stopping and self._throttle.rate == 0.0):
                self._move, self._stopping = None, False
                self._throttle.reset()
        elif self._stopping:
            self._stopping = False
        if self.state is State.ENABLED:
            self._send(Frame(p.FrameId.JOINT_COMMAND, p.encode_joints(self._target)))
        if self.state is State.ENABLED and self._grip is not None:
            self._drive_gripper(dt)
        if self.state is State.ENABLED and self._leaving and self._move is None:
            self._quiet()
            self._machine.to(State.MONITORING)

    def _drive_gripper(self, dt: float) -> None:
        assert self._grip is not None
        c = self.config
        closing = self._grip_goal > self._grip
        touching = closing and self.joints.gripper_effort > c.gripper_grip_effort
        self._grip_contact = self._grip_contact + 1 if touching else 0
        if self._grip_contact >= 5 and not self.gripper_holds:
            self.gripper_holds = True  # something is between the jaws: keep this target, do not press harder
            self._grip_goal = self._grip
        reach = c.gripper_speed * dt
        self._grip += float(np.clip(self._grip_goal - self._grip, -reach, reach))
        self._send(Frame(p.FrameId.GRIPPER_COMMAND, p.encode_gripper(self._grip)))

    def _toward(self, goal: np.ndarray, dt: float) -> np.ndarray:
        assert self._target is not None
        reach = self.config.max_speed * dt
        return self._target + np.clip(goal - self._target, -reach, reach)

    def _relax(self, dt: float) -> None:
        """After a fault with a working bus: takes the load off by leading the target to where the arm really is."""
        assert self._hold is not None
        self._target = self._toward(self._hold, dt)
        self._send(Frame(p.FrameId.JOINT_COMMAND, p.encode_joints(self._target)))
        if self._now >= self._hold_until or self._now - self.joints.time > self.config.feedback_timeout:
            self._quiet()

    def _send(self, frame: Frame) -> None:
        """The only place that sends. Every frame goes through the gate."""
        try:
            self.gate.check(frame.id, frame.data, self.joints.position)
            self.transport.send(frame)
        except GateError as e:
            self._fail(Reason.GATE, str(e))
            return
        except TransportError as e:
            self._fail(Reason.BUS, str(e))
            return
        self.sent += 1
        if self.record:
            self.record(self._now, "T", frame)

    def _fail(self, reason: Reason, detail: str) -> None:
        if self.state is State.FAULT:  # the attempt to relax failed as well
            self._quiet()
            return
        self.fault = Fault(reason, detail, self._now)
        relax = reason in HOLD_AFTER and self.state is State.ENABLED and self._target is not None
        self._machine.to(State.FAULT)
        self._move, self._grip, self._recovery = None, None, []
        if relax:
            self._target = self.gate.last if self.gate.last is not None else self._target
            self._hold, self._hold_until = self.joints.position.copy(), self._now + 1.0
        else:
            self._quiet()

    def _quiet(self) -> None:
        """Nothing is sent any more: closes the gate and makes the transport read-only."""
        self.gate.close()
        self.transport.read_only = True
        self._forget_motion()

    def _warn(self, text: str) -> None:
        if text not in self.warnings:
            self.warnings.append(text)
