"""The driver: listens to the arm, checks it, and moves it only after `enable`.

`Driver.step(now)` does everything once and is called 200 times a second, by `a1x.session.Session` in real time or by a
test with a clock of its own. No method waits, so every reaction can be tested to the millisecond.
"""

from __future__ import annotations

from collections.abc import Callable
from dataclasses import dataclass, field

import numpy as np

from a1x import protocol as p
from a1x.feedback import Tracker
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
#: So many frames in a row with impossible angles are a fault. One or two are ignored.
WRONG_FRAMES = 3
#: A late step moves the target on by so many periods at most. The gate allows no more in one frame.
LATEST = 1.25
#: After a fault: the target is at the arm when it is this close, in rad. The noise of the angles is ten times smaller.
AT_THE_ARM = 0.003
#: After a fault: of the first way of the target, in rad, at least half must bring it nearer to the arm.
RELAX_PROOF = 0.03
#: Waking a released arm: pause between the codes, longest wait for one step, largest distance of target and arm in rad.
RECOVERY_PAUSE, RECOVERY_LIMIT, RECOVERY_LEAD = 0.3, 2.0, float(np.deg2rad(1.0))


@dataclass
class JointState:
    """The last angles of the arm. `time` is the clock of the driver when the frame was read."""

    position: np.ndarray = field(default_factory=lambda: np.full(N_JOINTS, np.nan))
    velocity: np.ndarray = field(default_factory=lambda: np.zeros(N_JOINTS))
    effort: np.ndarray = field(default_factory=lambda: np.zeros(N_JOINTS))
    gripper: float = np.nan
    gripper_effort: float = 0.0
    time: float = -np.inf


@dataclass
class Recovery:
    """Where the driver is while it wakes a released arm.

    begin: nothing is sent. wake: code 1 is out, wait for living angles. hold: targets at the measured pose. clear:
    code 5 is out, the motors let go for a moment. again: code 6 is out, the arm takes targets.
    """

    stage: str
    since: float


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
        self.tracker = Tracker(self.kinematics.model)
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
        self._recovery: Recovery | None = None
        self._pressed = -np.inf
        self._bad_since = {Reason.STUCK: np.inf, Reason.OVERLOAD: np.inf}
        self._relax_until: float | None = None
        self._relax_from: np.ndarray | None = None  # the target at the moment of the fault
        self._relax_lead = np.zeros(N_JOINTS)  # and its distance from the arm
        self._grip: float | None = None  # the target that is being sent, None before the first one
        self._grip_goal: float | None = None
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

    @property
    def gripper_moving(self) -> bool:
        """The gripper has not reached its target. It may be paused by the dead man's switch."""
        return self._grip_goal is not None and self._grip_goal != self._grip

    @property
    def steady(self) -> bool:
        """The last angles agree with each other."""
        return self.tracker.steady(self._now)

    @property
    def alive(self) -> bool:
        """The last angles agree and are measured now: the arm can be enabled. A released one repeats its last frame."""
        return self.tracker.steady(self._now, alive=True)

    def connect(self) -> None:
        """Starts to listen."""
        self._machine.to(State.IDLE)

    def enable(self, *, i_understand_the_risk: bool = False, recover: bool = False) -> None:
        """Begins to send setpoints, first only the pose in which the arm stands.

        `recover` wakes an arm that was released. The motors let go for a moment while it does this: hold the arm.
        Its angles are old until code 1 has woken it, so no target leaves before new ones have come.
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
        if not self.steady:
            raise StateError("the last angles do not agree or their frames have an unknown end: wait and look at them")
        if not recover and not self.alive:
            raise StateError("the arm repeats the same frame, it may just have been released: wait and look at it")
        self._forget_motion()
        self.gate.open(self.joints.position, recover=recover)
        try:
            self._discard()  # an old target that still waits in the adapter would leave before the new one
        except TransportError as e:
            self.gate.close()
            raise StateError(f"old frames may still wait in the adapter, plug it in again: {e}") from e
        self.transport.read_only = False
        self._machine.to(State.ENABLED)
        if recover:
            self._recovery = Recovery("begin", self._now)
        else:
            self._target = self.joints.position.copy()
            self._stream_since = self._now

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
        self._pressed = -np.inf  # a press from before the request does not count for it
        self._throttle.reset()
        return plan

    def grip(self, opening: float) -> None:
        """Moves the gripper: 0 closed, 1 open, linear in the angle of its motor. Stops by itself at an object.

        It needs the dead man's switch like every move: without it the target stands still, and before the first press
        nothing is sent to the gripper at all. It keeps what it holds when the switch is released.
        """
        if not self.ready:
            raise StateError("the arm is not ready")
        if not 0.0 <= opening <= 1.0:
            raise ValueError("opening is between 0 and 1")
        if self.status and self.status[6] & p.StatusBit.GRIPPER_FAULT:
            raise StateError("the gripper reports an error, only switching the arm off and on clears it")
        c = self.config
        self._grip_goal = c.gripper_closed + opening * (c.gripper_open - c.gripper_closed)
        self.gripper_holds, self._grip_contact = False, 0
        self._pressed = -np.inf

    def stop(self) -> None:
        """Soft stop: slows down on the planned line and then holds the arm where it is. The gripper stops at once.

        While a released arm is being woken this ends the waking: no further function code leaves, and the driver goes
        quiet. Only after code 5 the motors are loose, then code 6 follows first.
        """
        if self._recovery:
            self._leaving = True
        self._stopping = True
        self._grip_goal = self._grip

    def disable(self) -> None:
        """Soft stop, then the driver goes quiet. The powered arm keeps its pose by itself."""
        if self.state is State.ENABLED:
            self.stop()
            self._leaving = True

    def reset(self) -> None:
        """Leaves a fault. The driver listens again, it does not go on with the old move."""
        if self.state is not State.FAULT:
            raise StateError("there is no fault")
        self.fault = None
        self._quiet()
        self._machine.to(State.IDLE)

    def abort(self, detail: str) -> None:
        """Goes quiet at once, because nobody will call `step` any more."""
        if self.state is not State.DISCONNECTED:
            self._fail(Reason.LOOP, detail)

    def recording_failed(self, error: Exception) -> None:
        """A session that cannot be written down, for example on a full disk, is stopped. There is no second try."""
        self.record = None
        self._warn(f"the recording ends here: {error}")
        if self.state not in (State.FAULT, State.DISCONNECTED):
            self._fail(Reason.RECORDING, str(error))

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
            self._drive(min(dt, LATEST * self.gate.period))
        elif self.state is State.FAULT and self._relax_until is not None:
            self._relax(min(dt, LATEST * self.gate.period))

    def _read(self, frame: Frame) -> None:
        self.received += 1
        self._write("R", frame)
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
                if not self._believe(fb, frame.data):
                    return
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

    def _believe(self, fb: p.Feedback, data: bytes) -> bool:
        """Refuses angles that cannot be true. Several in a row stop the driver, and then it does not follow them."""
        sending = self.state is State.ENABLED or self._relax_until is not None
        waking = self._recovery is not None and self._recovery.stage in ("begin", "wake")
        streaming = sending and self._recovery is None
        if self.tracker.accept(fb, data, self._now, commanded=streaming, jump=waking or not sending):
            return True
        if self.tracker.in_a_row:
            self._warn("frames with impossible angles were ignored")
        if sending and not waking and self.tracker.in_a_row >= WRONG_FRAMES:
            self._fail(Reason.FEEDBACK_WRONG, f"{self.tracker.in_a_row} frames in a row")
        return False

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
            self._grip = self._grip_goal = None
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
        if self._recovery:
            if self._leaving and self._recovery.stage != "clear":
                self._leave()
                return
            self._wake(self._recovery, dt)
            if self._target is None:  # nothing is known about the pose yet, so there is no target to send
                return
        assert self._target is not None
        pressed = self._now - self._pressed <= self.config.deadman_timeout
        if self._move is not None:
            self._move_time += self._throttle.advance(dt, pressed and not self._stopping)
            self._target = self._move.at(self._move_time)
            if self._move_time >= self._move.duration or (self._stopping and self._throttle.rate == 0.0):
                self._move, self._stopping = None, False
                self._throttle.reset()
        elif self._stopping:
            self._stopping = False
        if self.state is State.ENABLED:
            self._send(Frame(p.FrameId.JOINT_COMMAND, p.encode_joints(self._target)))
        if self.state is State.ENABLED and self._grip_goal is not None:
            self._drive_gripper(dt, pressed)
        if self.state is State.ENABLED and self._leaving and self._move is None and self._recovery is None:
            self._leave()

    def _leave(self) -> None:
        """The end of a session without a fault: quiet, but still listening."""
        self._quiet()
        self._machine.to(State.MONITORING)

    def _wake(self, r: Recovery, dt: float) -> None:
        """One step of waking a released arm. A target exists only after the arm has reported living angles again."""
        waited, q = self._now - r.since, self.joints.position
        if self._target is not None:
            self._target = self._toward(self.gate.clip(q), dt)
        if waited > RECOVERY_LIMIT:
            what = {"wake": "no living angles after code 1"}.get(r.stage, "the arm does not stand at its target")
            self._fail(Reason.RECOVERY, what)
            return
        if waited < RECOVERY_PAUSE:
            return
        still = bool(np.all(np.abs(self.joints.velocity) <= self.config.settle_speed))
        if r.stage == "begin":
            self.tracker.forget()  # the old angles say nothing about the place where the arm is now
            self._send(Frame(p.FrameId.FUNCTION, p.encode_function(p.Function.ENABLE), fd=False))
            r.stage, r.since = "wake", self._now
        elif r.stage == "wake":
            if still and self.alive and self._start_at(q, waking=True):
                r.stage, r.since = "hold", self._now
        elif still and self._target is not None and np.abs(self._target - q).max() <= RECOVERY_LEAD:
            if r.stage == "again":  # the arm may have sunk a little: the session begins at the pose it has now
                self._recovery = None
                self._start_at(q, waking=False)
                return
            code, r.stage = (p.Function.CLEAR, "clear") if r.stage == "hold" else (p.Function.ENABLE_AGAIN, "again")
            r.since = self._now
            self._send(Frame(p.FrameId.FUNCTION, p.encode_function(code), fd=False))

    def _start_at(self, q: np.ndarray, *, waking: bool) -> bool:
        """The measured pose becomes the target."""
        try:
            self.gate.move_to(q) if waking else self.gate.open(q)
        except GateError as e:
            self._fail(Reason.RECOVERY, str(e))
            return False
        self._target = q.copy()
        self._stream_since = self._changed = self._now
        return True

    def _drive_gripper(self, dt: float, pressed: bool) -> None:
        assert self._grip_goal is not None
        c = self.config
        if self._grip is None:
            if not pressed:
                return
            # before its first command the gripper reports an angle beyond "open": then it opens first
            self._grip = float(np.clip(self.joints.gripper, c.gripper_open, c.gripper_closed))
        closing = self._grip_goal > self._grip
        touching = closing and self.joints.gripper_effort > c.gripper_grip_effort
        self._grip_contact = self._grip_contact + 1 if touching else 0
        if self._grip_contact >= 5 and not self.gripper_holds:
            self.gripper_holds = True  # something is between the jaws: keep this target, do not press harder
            self._grip_goal = self._grip
        reach = c.gripper_speed * dt if pressed else 0.0
        self._grip += float(np.clip(self._grip_goal - self._grip, -reach, reach))
        self._send(Frame(p.FrameId.GRIPPER_COMMAND, p.encode_gripper(self._grip)))

    def _toward(self, goal: np.ndarray, dt: float) -> np.ndarray:
        assert self._target is not None
        reach = self.config.max_speed * dt
        return self._target + np.clip(goal - self._target, -reach, reach)

    def _relax(self, dt: float) -> None:
        """After a fault with a working bus: takes the load off by leading the target to where the arm is now.

        It ends as soon as the target is there. A stuck joint stays where it is, so every step brings the target nearer.
        If it does not, the joint follows the target: the angle is wrong or something heavy hangs on the arm, and going
        on would only lead the arm away. And the target never goes further than `gate_lead` from where it was.
        """
        assert self._relax_until is not None and self._relax_from is not None and self._target is not None
        if self._now >= self._relax_until or self._now - self.joints.time > self.config.feedback_timeout:
            self._quiet()
            return
        q, moved = self.joints.position, np.abs(self._target - self._relax_from)
        nearer = self._relax_lead - np.abs(q - self._target)
        if np.any((moved >= RELAX_PROOF) & (nearer < moved / 2)):
            self._quiet()
            return
        reach = self.config.gate_lead
        goal = np.clip(q, self._relax_from - reach, self._relax_from + reach)
        if np.abs(goal - self._target).max() <= AT_THE_ARM:
            self._quiet()
            return
        self._target = self._toward(goal, dt)
        self._send(Frame(p.FrameId.JOINT_COMMAND, p.encode_joints(self._target)))

    def _send(self, frame: Frame) -> None:
        """The only place that sends. Every frame goes through the gate."""
        try:
            fresh = self._now - self.joints.time <= self.config.feedback_timeout
            self.gate.check(frame.id, frame.data, self.joints.position if fresh else np.full(N_JOINTS, np.nan))
            self.transport.send(frame)
        except GateError as e:
            self._fail(Reason.GATE, str(e))
            return
        except TransportError as e:
            self._fail(Reason.BUS, str(e))
            return
        self.sent += 1
        self._write("T", frame)

    def _write(self, direction: str, frame: Frame) -> None:
        if self.record:
            try:
                self.record(self._now, direction, frame)
            except (OSError, ValueError) as e:
                self.recording_failed(e)

    def _fail(self, reason: Reason, detail: str) -> None:
        if self.state is State.FAULT:  # the attempt to relax failed as well
            self._quiet()
            return
        self.fault = Fault(reason, detail, self._now)
        relax = reason in HOLD_AFTER and self.state is State.ENABLED and self._target is not None
        relax = relax and self._recovery is None
        self._machine.to(State.FAULT)
        self._move = self._grip = self._grip_goal = self._recovery = None
        if relax:
            self.gate.relaxing = True
            self._target = self.gate.last if self.gate.last is not None else self._target
            self._relax_until, self._relax_from = self._now + 1.0, self._target.copy()
            self._relax_lead = np.abs(self.joints.position - self._target)
        else:
            self._quiet()

    def _quiet(self) -> None:
        """Nothing is sent any more: closes the gate, makes the transport read-only, drops what waits in the adapter."""
        self.gate.close()
        self.transport.read_only = True
        self._forget_motion()
        try:
            self._discard()
        except TransportError as e:
            self._warn(f"frames may still wait in the adapter, unplug it before the cable is back: {e}")

    def _discard(self) -> None:
        if not self.transport.discard():
            self._warn("this bus cannot drop waiting frames: after a pulled cable end the program before you plug in")

    def _warn(self, text: str) -> None:
        if text not in self.warnings:
            self.warnings.append(text)
