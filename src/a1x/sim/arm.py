"""The simulated arm: masses from the URDF, six position servos, a gripper, and faults that can be switched on.

What the arm does with frames follows the public notes (docs/PROTOCOL.md). Stiffness, friction, delays and the time
after which the arm notices silence are not published: the values in `SimConfig` are assumptions, chosen so that the arm
moves in a believable way. Nothing here proves how the real arm behaves.
"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass, field

import numpy as np

from a1x import protocol as p
from a1x.dynamics import Dynamics
from a1x.model import N_JOINTS
from a1x.transport import Frame, Transport

GRIPPER_AT_REST = -2.88  # value of group 7 before the first gripper command, from the notes
HARD_STOP = 0.034  # rad behind the limits of the URDF, an assumption
GRIPPER_STIFFNESS = 13.9  # effort per rad behind a stop: 7.8 at 0.56 rad in the notes


@dataclass
class SimConfig:
    """Assumed properties of the servos."""

    stiffness: tuple[float, ...] = (900.0, 1500.0, 900.0, 250.0, 120.0, 60.0)
    damping: tuple[float, ...] = (32.0, 50.0, 26.0, 6.0, 3.0, 1.5)
    armature: tuple[float, ...] = (0.08, 0.12, 0.08, 0.02, 0.01, 0.01)
    coulomb: tuple[float, ...] = (0.4, 0.6, 0.4, 0.15, 0.1, 0.1)
    delay_ticks: int = 1  # of 5 ms, in both directions
    noise: float = 1.0  # counts of the bus on the angles
    command_timeout: float = 0.1  # after this silence the arm keeps the pose in which it is
    payload: float = 0.0  # kg between the fingers
    seed: int = 0


@dataclass
class SimArm:
    """One arm on a bus. `tick(now)` is called every 5 ms."""

    transport: Transport
    config: SimConfig = field(default_factory=SimConfig)
    q: np.ndarray = field(default_factory=lambda: np.array([0.0, 0.0, 0.026, 0.0, 0.0, 0.0]))
    # faults and events that a test can change at any time
    powered: bool = True
    plugged: bool = True
    loss: float = 0.0  # share of the frames that get lost, in each direction
    stuck: set[int] = field(default_factory=set)
    object_at: float | None = None  # angle of the gripper at which it touches an object
    gripper_fault: bool = False

    def __post_init__(self) -> None:
        self.transport.read_only = False
        self.dynamics = Dynamics()
        self.q = np.asarray(self.q, float).copy()
        self.v = np.zeros(N_JOINTS)
        self.torque = np.zeros(N_JOINTS)
        self.reference = self.q.copy()
        self.engaged, self.deaf, self.released, self.disconnected = True, False, False, False
        self.gripper, self._grip_target, self.gripper_effort = -1.49, None, 0.0
        self._limp_until = -np.inf
        self._heard = self._heard_grip = -np.inf
        self._any_command = False
        self._count = 0
        self._rng = np.random.default_rng(self.config.seed)
        self._inbox: deque[tuple[int, Frame]] = deque()
        self._outbox: deque[tuple[int, Frame]] = deque()
        self._frozen: Frame | None = None

    def release(self) -> None:
        """Function code 2: the motors let go and the arm repeats its last frame. The driver never sends it."""
        self.released, self.disconnected, self.engaged = True, True, False
        self._frozen = self._feedback()

    def power_cycle(self) -> None:
        """Switched off and on again, the arm stays where it lies."""
        fresh = SimArm(self.transport, self.config, self.q)
        fresh._count = self._count
        self.__dict__.update(fresh.__dict__)

    def tick(self, now: float) -> None:
        """Reads commands, moves for 5 ms, answers."""
        self._listen()
        while self._inbox and self._inbox[0][0] <= self._count:
            self._obey(self._inbox.popleft()[1], now)
        if self.engaged and now - self._heard > self.config.command_timeout and self._heard > -np.inf:
            self.reference, self._heard = self.q.copy(), -np.inf  # silence: keep the present pose
        c = self.config
        mass, hold = self.dynamics.terms(self.q, c.payload)
        own = hold if not c.payload else self.dynamics.terms(self.q)[1]  # the servos know the arm, not the payload
        before = self.q.copy()
        for _ in range(5):
            self._integrate(0.001, now, mass, hold, own)
        points = self.dynamics.kin.points
        if points(self.q)[3:, 2].min() < 0.0 <= points(before)[3:, 2].min():
            self.q, self.v = before, np.zeros(N_JOINTS)  # it lies on the table
        self._move_gripper(0.005, now)
        self._speak(now)
        self._count += 1

    def _lost(self) -> bool:
        return not self.plugged or not self.powered or (self.loss > 0.0 and self._rng.random() < self.loss)

    def _listen(self) -> None:
        while (frame := self.transport.receive()) is not None:
            if not self._lost():
                self._inbox.append((self._count + self.config.delay_ticks, frame))

    def _obey(self, frame: Frame, now: float) -> None:
        if not self.powered:
            return
        self._any_command = True
        if frame.id == p.FrameId.JOINT_COMMAND and not self.released:
            self._heard = now
            if not self.deaf:
                self.reference = p.decode_command(frame.data)[:, 0].copy()
        elif frame.id == p.FrameId.GRIPPER_COMMAND and not self.released:
            self._heard_grip = now
            if not self.gripper_fault:
                self._grip_target = float(p.decode_command(frame.data)[0, 0])
        elif frame.id == p.FrameId.FUNCTION:
            code = frame.data[0]
            if code == p.Function.ENABLE:
                if self.released:
                    self.deaf, self.reference = True, self.q.copy()
                self.released, self.engaged, self._frozen = False, True, None
            elif code == p.Function.CLEAR:
                self.disconnected, self._limp_until = False, now + 0.05
            elif code == p.Function.ENABLE_AGAIN:
                self.deaf = False

    def _integrate(self, h: float, now: float, mass: np.ndarray, hold: np.ndarray, own: np.ndarray) -> None:
        c = self.config
        rub = np.array(c.coulomb) / np.maximum(np.abs(self.v), 0.01) + 0.2
        on = self.powered and self.engaged and now >= self._limp_until
        limit = self.dynamics.kin.model.effort
        k, d = (np.array(c.stiffness), np.array(c.damping)) if on else (np.zeros(N_JOINTS), np.zeros(N_JOINTS))
        push = own.copy() if on else np.zeros(N_JOINTS)
        locked = np.zeros(N_JOINTS)
        locked[list(self.stuck)] = 1e9
        self.v[list(self.stuck)] = 0.0
        for _ in range(3):  # joints at their torque limit get a constant torque and the step is solved again
            left = mass + np.diag(np.array(c.armature) + locked + h * (d + rub) + h * h * k)
            right = h * (k * (self.reference - self.q - h * self.v) - d * self.v + push - hold - rub * self.v)
            dv = np.linalg.solve(left, right)
            v = self.v + dv
            torque = k * (self.reference - self.q - h * v) - d * v + push
            over = np.abs(torque) > limit + 1e-9
            if not over.any():
                break
            push = np.where(over, np.sign(torque) * limit, push)
            k, d = np.where(over, 0.0, k), np.where(over, 0.0, d)
        self.torque = torque
        q = self.q + h * v
        low, high = self.dynamics.kin.model.lower - HARD_STOP, self.dynamics.kin.model.upper + HARD_STOP
        v = np.where((q < low) | (q > high), 0.0, v)
        self.q, self.v = np.clip(q, low, high), v

    def _move_gripper(self, h: float, now: float) -> None:
        if not self.powered or self._grip_target is None or self.gripper_fault:
            self.gripper_effort = 0.0
            return
        end = 0.039 if self.object_at is None else self.object_at
        goal = float(np.clip(self._grip_target, -1.992, end))
        way = float(np.clip(goal - self.gripper, -3.0 * h, 3.0 * h))
        self.gripper += way
        press = GRIPPER_STIFFNESS * (self._grip_target - self.gripper) if abs(way) < 1e-4 else 0.0
        self.gripper_effort = press + 0.2 * float(np.sign(way)) * (abs(way) > 1e-4)

    def _feedback(self) -> Frame:
        noise = self._rng.normal(0.0, self.config.noise / p.POSITION_SCALE, p.N_GROUPS) if self.config.noise else 0.0
        jaw = self.gripper if self._grip_target is not None else GRIPPER_AT_REST
        position = np.append(self.q, jaw) + noise
        return Frame(
            p.FrameId.FEEDBACK,
            p.encode_feedback(position, np.append(self.v, 0.0), np.append(self.torque, self.gripper_effort)),
        )

    def _speak(self, now: float) -> None:
        if not self.powered:
            self._outbox.clear()
            return
        due = self._count + self.config.delay_ticks
        self._outbox.append((due, self._frozen or self._feedback()))
        if self._count % 200 == 100:
            quiet = p.StatusBit.COMMAND_TIMEOUT
            word = (quiet if now - self._heard > self.config.command_timeout or self.deaf else 0) | (
                p.StatusBit.DISCONNECT if self.disconnected else 0
            )
            grip = (quiet if now - self._heard_grip > self.config.command_timeout else 0) | (
                p.StatusBit.GRIPPER_FAULT if self.gripper_fault else 0
            )
            self._outbox.append((due, Frame(p.FrameId.STATUS, p.encode_status((int(word),) * 6 + (int(grip),)))))
        if self._count % 200 == 150:
            text = bytearray(64)
            text[7] = 2 if self._any_command else 1
            text[8:11] = b"SIM"
            self._outbox.append((due, Frame(p.FrameId.VERSION, bytes(text))))
        while self._outbox and self._outbox[0][0] <= self._count:
            frame = self._outbox.popleft()[1]
            if not self._lost():
                self.transport.send(frame)
