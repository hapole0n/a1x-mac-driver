"""Limits of the driver, and the gate: the last check of every frame before it leaves the computer."""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from a1x.kinematics import Kinematics
from a1x.model import N_JOINTS
from a1x.protocol import RECOVERY, FrameId, Function, ProtocolError, decode_command

#: The driver never plans faster than this, whatever the configuration says. The motors could do 10 rad/s and more.
HARD_SPEED_CAP = 0.6
#: Function codes 5 and 6 leave only while the target is this close to the arm, in rad.
CODE_LEAD = 0.02
#: Smallest and largest value of every field of `SafetyConfig`. A value outside would switch the check off or make it
#: useless. The gripper may use the way between its two stops, from the notes in docs/PROTOCOL.md.
ALLOWED = {
    "max_speed": (1e-3, HARD_SPEED_CAP),
    "max_acceleration": (1e-2, 3.0),
    "max_jerk": (1e-2, 30.0),
    "joint_margin": (float(np.deg2rad(1.0)), 0.5),
    "start_tolerance": (0.0, 0.08),
    "max_lead": (0.01, 0.15),
    "stuck_time": (0.01, 0.3),
    "gate_lead": (0.02, 0.25),
    "max_effort": (1.0, 25.0),
    "overload_time": (0.0, 0.5),
    "feedback_timeout": (0.01, 0.1),
    "frozen_time": (0.05, 2.0),
    "stall_timeout": (0.01, 0.2),
    "deadman_timeout": (0.02, 0.5),
    "ramp_time": (0.05, 1.0),
    "status_timeout": (1.2, 5.0),
    "settle_speed": (1e-3, 0.1),
    "min_height": (0.01, 0.5),
    "gripper_open": (-1.99, 0.0),
    "gripper_closed": (-1.9, 0.05),
    "gripper_speed": (1e-2, 2.0),
    "gripper_grip_effort": (0.1, 3.0),
}


@dataclass(frozen=True)
class SafetyConfig:
    """Everything that decides when the arm may move and when it stops. Angles in rad, times in s."""

    max_speed: float = 0.2
    max_acceleration: float = 0.6
    max_jerk: float = 3.0
    joint_margin: float = float(np.deg2rad(3.0))
    start_tolerance: float = 0.06  # the elbow of an arm at rest may read a little outside its limit
    max_lead: float = 0.08  # target ahead of the measured angle: longer than stuck_time means a stuck joint
    stuck_time: float = 0.15
    gate_lead: float = 0.18  # the gate refuses a target that is further away, whatever the reason
    max_effort: float = 20.0
    overload_time: float = 0.1
    feedback_timeout: float = 0.05
    frozen_time: float = 1.0
    stall_timeout: float = 0.1
    deadman_timeout: float = 0.25
    ramp_time: float = 0.4  # soft start and soft stop
    status_timeout: float = 2.5
    settle_speed: float = 0.05
    min_height: float = 0.03  # of every joint after the shoulder and of the fingertips above the table
    gripper_open: float = -1.95
    gripper_closed: float = 0.04
    gripper_speed: float = 1.0
    gripper_grip_effort: float = 1.2

    def __post_init__(self) -> None:
        """Refuses every value outside `ALLOWED`, and combinations that make no sense."""
        for name, (low, high) in ALLOWED.items():
            if not low <= getattr(self, name) <= high:  # NaN fails as well
                raise ValueError(f"{name} must be between {low:.4g} and {high:.4g}, got {getattr(self, name)}")
        if self.max_lead + HARD_SPEED_CAP * self.stuck_time > self.gate_lead:
            raise ValueError("the gate would refuse frames before a stuck joint is recognised")
        if self.gripper_open >= self.gripper_closed:
            raise ValueError("gripper_open must be below gripper_closed")


class GateError(RuntimeError):
    """The gate refused a frame. Nothing was sent."""


@dataclass
class Gate:
    """Reads every outgoing frame back from its bytes and compares it with the limits and with the measured pose.

    It does not trust the code that made the frame. One wrong number in a trajectory must not reach the bus.
    """

    config: SafetyConfig
    kinematics: Kinematics = field(default_factory=Kinematics)
    period: float = 1.0 / 200.0
    refused: int = 0
    _last: np.ndarray | None = None
    _last_grip: float | None = None
    #: The driver sets this after a fault: the target may be far from the arm, but every step has to bring it nearer.
    relaxing: bool = False
    #: Function codes that may still leave, in this order. Empty except while a released arm is woken.
    _codes: tuple[int, ...] = ()
    _low: np.ndarray = field(default_factory=lambda: np.zeros(N_JOINTS))
    _high: np.ndarray = field(default_factory=lambda: np.zeros(N_JOINTS))
    _streaming: bool = False
    _floor: float = 0.0

    def open(self, start: np.ndarray, *, recover: bool = False) -> None:
        """Begins a session at the measured pose. A joint that starts outside the margin may only move back inside.

        With `recover` the three function codes that wake a released arm may leave, once and in their order.
        """
        model, c = self.kinematics.model, self.config
        if np.any(start < model.lower - c.start_tolerance) or np.any(start > model.upper + c.start_tolerance):
            raise GateError(
                "the arm stands outside its joint limits: " + np.array2string(np.rad2deg(start), precision=1)
            )
        slack = 2e-3
        self._low = np.minimum(model.lower + c.joint_margin, start - slack)
        self._high = np.maximum(model.upper - c.joint_margin, start + slack)
        self._floor = min(c.min_height, self.height(start) - 5e-3)
        self._last, self._last_grip, self._streaming, self.relaxing = start.copy(), None, False, False
        self._codes = tuple(int(c) for c in RECOVERY) if recover else ()

    def move_to(self, start: np.ndarray) -> None:
        """After code 1 the arm reports living angles again: the session goes on from this pose."""
        if self._last is None or self._codes != tuple(int(c) for c in RECOVERY[1:]):
            raise GateError("only an arm that has just been woken may be somewhere else")
        self.open(start)
        self._codes = tuple(int(c) for c in RECOVERY[1:])

    def close(self) -> None:
        """Ends the session: from now on every frame is refused."""
        self._last, self._last_grip, self._streaming, self.relaxing = None, None, False, False
        self._codes = ()

    def clip(self, q: np.ndarray) -> np.ndarray:
        """The nearest angles inside the limits of the session."""
        return np.clip(q, self._low, self._high)

    @property
    def last(self) -> np.ndarray | None:
        """The last joint target that was allowed to leave."""
        return None if self._last is None else self._last.copy()

    def height(self, q: np.ndarray) -> float:
        """Height of the lowest point after the shoulder above the plane on which the base stands, in m."""
        return float(self.kinematics.points(q)[3:, 2].min())

    def check_pose(self, q: np.ndarray) -> None:
        """Refuses a pose outside the limits of the session or too close to the table."""
        q = np.asarray(q, float)
        if q.shape != (N_JOINTS,) or not np.all(np.isfinite(q)):
            raise GateError("a pose needs six finite angles")
        tol = 3e-4  # one count of the bus is 0.0002 rad
        bad = np.flatnonzero((q < self._low - tol) | (q > self._high + tol))
        if bad.size:
            i = int(bad[0])
            low, high = np.rad2deg(self._low[i]), np.rad2deg(self._high[i])
            raise GateError(f"J{i + 1} = {np.rad2deg(q[i]):.1f} deg is outside {low:.1f} to {high:.1f} deg")
        height = self.height(q)
        if height < self._floor - 1e-3:
            raise GateError(
                f"the pose is {height * 1000:.0f} mm above the table, the limit is {self._floor * 1000:.0f}"
            )

    def check(self, frame_id: int, data: bytes, measured: np.ndarray) -> None:
        """Raises `GateError` if this frame must not leave the computer.

        `measured` are angles that the caller trusts now, NaN if it has none: then nothing leaves.
        """
        try:
            self._check(frame_id, data, measured)
        except (GateError, ProtocolError) as e:
            self.refused += 1
            raise GateError(str(e)) from None

    def _check(self, frame_id: int, data: bytes, measured: np.ndarray) -> None:
        if self._last is None:
            raise GateError("no session is open")
        if np.shape(measured) != (N_JOINTS,) or not np.all(np.isfinite(measured)):
            raise GateError("there is no trusted measurement to compare with")
        if frame_id == FrameId.FUNCTION:
            if len(data) != 1 or data[0] not in {int(f) for f in RECOVERY}:
                raise GateError(f"function frame {data.hex()} is not allowed")
            if not self._codes or data[0] != self._codes[0]:
                raise GateError(f"function code {data[0]} does not belong here")
            if data[0] != Function.ENABLE:  # at 5 the motors let go, at 6 they obey: the target has to be at the arm
                if not self._streaming:
                    raise GateError("a function frame needs a running stream of setpoints")
                if np.abs(self._last - measured).max() > CODE_LEAD:
                    raise GateError("the target is not at the arm, function code refused")
            elif self._streaming:
                raise GateError("function code 1 comes before the first target")
            self._codes = self._codes[1:]
            return
        if frame_id == FrameId.JOINT_COMMAND:
            if len(self._codes) == len(RECOVERY):
                raise GateError("no target before the arm has been woken")
            if len(data) not in (60, 64) or any(data[60:]):
                raise GateError("a joint command has 60 bytes and zeros behind them")
            fields = decode_command(data)
            self._check_fields(fields)
            q = fields[:, 0]
            self.check_pose(q)
            step = np.abs(q - self._last)
            # 25 % above the planned speed, plus one count of the bus on each side
            allowed = 1.25 * self.config.max_speed * self.period + 2.0 / 4700.0
            if np.any(step > allowed):
                raise GateError(
                    f"J{int(step.argmax()) + 1} would jump by {np.rad2deg(step.max()):.2f} deg in one frame"
                )
            lead = np.abs(q - measured)
            far = lead > self.config.gate_lead
            if self.relaxing:  # only towards the arm: the noise of the angles is a few counts of the bus
                far &= lead > np.abs(self._last - measured) + 1e-6
            if np.any(far):
                raise GateError(f"J{int(lead.argmax()) + 1} is {np.rad2deg(lead.max()):.1f} deg away from its target")
            self._last, self._streaming = q, True
            return
        if frame_id == FrameId.GRIPPER_COMMAND:
            if len(data) not in (10, 12) or any(data[10:]):
                raise GateError("a gripper command has 10 bytes and zeros behind them")
            fields = decode_command(data)
            self._check_fields(fields)
            p, c = float(fields[0, 0]), self.config
            if not c.gripper_open - 1e-3 <= p <= c.gripper_closed + 1e-3:
                raise GateError(f"gripper target {p:.2f} rad is outside {c.gripper_open} to {c.gripper_closed}")
            if self._last_grip is not None and abs(p - self._last_grip) > 1.25 * c.gripper_speed * self.period + 5e-4:
                raise GateError("the gripper target jumps")
            self._last_grip = p
            return
        raise GateError(f"frame 0x{frame_id:03x} is not a command that this driver knows")

    @staticmethod
    def _check_fields(fields: np.ndarray) -> None:
        if np.any(fields[:, 1] != 0.0) or np.any(fields[:, 4] != 0.0):
            raise GateError("the speed and torque fields must be 0")
        if np.any(fields[:, 2] <= 0.0) or np.any(fields[:, 2] > 50.0) or np.any(fields[:, 3] > 5.0):
            raise GateError("gains outside the usual range")
