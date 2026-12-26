"""Frames of the A1X on its CAN FD bus.

The vendor does not publish them. The identifiers, the order of the fields and the scales come from the public notes of
the package `galaxeo` (docs/PROTOCOL.md there), whose authors read them out of a library of the vendor and compared them
with a live arm. This module is written from that description. `docs/PROTOCOL.md` of this repository says for every fact
where it comes from.
All numbers are big-endian int16.
"""

from __future__ import annotations

import struct
from dataclasses import dataclass
from enum import IntEnum, IntFlag

import numpy as np

from a1x.model import N_JOINTS


class FrameId(IntEnum):
    """Identifiers on the bus. H: sent by the computer, A: sent by the arm."""

    HEARTBEAT = 0x023  # H, 1 byte, 2 to 4 times a second from the program of the vendor. This driver never sends it
    JOINT_COMMAND = 0x050  # H, 60 bytes
    GRIPPER_COMMAND = 0x051  # H, 10 bytes
    FEEDBACK = 0x052  # A, 48 bytes, 200 times a second
    FUNCTION = 0x053  # H, 1 byte
    STATUS = 0x054  # A, 16 bytes, once a second
    VERSION = 0x055  # A, 64 bytes, once a second


#: Only a computer sends these. From somebody else they mean that another program is on the bus.
HOST_IDS = frozenset({FrameId.HEARTBEAT, FrameId.JOINT_COMMAND, FrameId.GRIPPER_COMMAND, FrameId.FUNCTION})
FEEDBACK_HZ = 200.0
N_GROUPS = N_JOINTS + 1  # six joints and the gripper

POSITION_SCALE = 4700.0  # counts per rad
VELOCITY_SCALE = 750.0  # counts per rad/s
EFFORT_SCALE = 600.0  # counts per unit of effort, the unit is probably Nm
COMMAND_SCALES = np.array([POSITION_SCALE, VELOCITY_SCALE, 60.0, 150.0, EFFORT_SCALE])
COMMAND_LOW = np.array([-6.5, -40.0, 0.0, 0.0, -50.0])
COMMAND_HIGH = np.array([6.5, 40.0, 500.0, 200.0, 50.0])

FEEDBACK_FOOTER = bytes.fromhex("5c2e0024a827")

#: Gains that are sent with every command. The arm of the authors of the notes ignored them, but it must not see 0.
KP, KD = 20.0, 1.0


class Function(IntEnum):
    """Codes for the frame FUNCTION. Codes 2, 3 and 4 make the arm limp and it has no brakes: they are left out."""

    ENABLE = 1
    CLEAR = 5
    ENABLE_AGAIN = 6


#: Wakes an arm that was released. From code 1 on targets at the measured pose must be streamed, code 5 needs them.
RECOVERY = (Function.ENABLE, Function.CLEAR, Function.ENABLE_AGAIN)


class StatusBit(IntFlag):
    """Known bits of the status word of a joint."""

    DISCONNECT = 0x0002
    COMMAND_TIMEOUT = 0x0010  # no commands arrive: normal for an arm at rest
    GRIPPER_FAULT = 0x1000  # only a power cycle clears it


class ProtocolError(ValueError):
    """A frame that does not have the expected form."""


@dataclass(frozen=True)
class Feedback:
    """One frame 0x052: seven values each, the six joints and then the gripper."""

    position: np.ndarray
    velocity: np.ndarray
    effort: np.ndarray
    footer_ok: bool = True


def _to_counts(values: np.ndarray, scales: np.ndarray | float) -> np.ndarray:
    """Counts as int16, cut towards zero as the vendor does."""
    return np.clip(np.trunc(np.asarray(values, float) * scales), -32768, 32767).astype(">i2")


def _encode_groups(positions: np.ndarray, kp: float, kd: float) -> bytes:
    positions = np.asarray(positions, float)
    if not np.all(np.isfinite(positions)):
        raise ProtocolError("a target is not a finite number")
    if kp <= 0.0:
        raise ProtocolError("kp must be above 0, an arm that gets kp 0 stops listening")
    fields = np.zeros((len(positions), 5))
    fields[:, 0], fields[:, 2], fields[:, 3] = positions, kp, kd
    return _to_counts(np.clip(fields, COMMAND_LOW, COMMAND_HIGH), COMMAND_SCALES).tobytes()


def encode_joints(positions: np.ndarray, kp: float = KP, kd: float = KD) -> bytes:
    """Data of 0x050: target angles of the six joints in rad. The speed and torque fields are always 0."""
    if len(positions) != N_JOINTS:
        raise ProtocolError(f"expected {N_JOINTS} joints, got {len(positions)}")
    return _encode_groups(positions, kp, kd)


def encode_gripper(position: float, kp: float = KP, kd: float = KD) -> bytes:
    """Data of 0x051: target angle of the gripper motor in rad, more negative is more open."""
    return _encode_groups(np.array([position]), kp, kd)


def decode_command(data: bytes) -> np.ndarray:
    """Fields (n, 5) of 0x050 or 0x051: position, speed, kp, kd, torque. Padding bytes at the end are ignored."""
    groups = N_JOINTS if len(data) >= 60 else 1
    if len(data) < 10 * groups:
        raise ProtocolError(f"a command of {len(data)} bytes is too short")
    return np.frombuffer(data, ">i2", count=5 * groups).reshape(groups, 5) / COMMAND_SCALES


def encode_function(code: Function) -> bytes:
    """Data of 0x053. Only the codes in `Function` can be built."""
    return bytes([Function(code)])


def decode_feedback(data: bytes) -> Feedback:
    """Reads 0x052."""
    if len(data) != 48:
        raise ProtocolError(f"feedback has 48 bytes, got {len(data)}")
    raw = np.frombuffer(data, ">i2", count=3 * N_GROUPS).reshape(N_GROUPS, 3)
    return Feedback(
        raw[:, 0] / POSITION_SCALE, raw[:, 1] / VELOCITY_SCALE, raw[:, 2] / EFFORT_SCALE, data[42:] == FEEDBACK_FOOTER
    )


def encode_feedback(position: np.ndarray, velocity: np.ndarray, effort: np.ndarray) -> bytes:
    """The arm's side of `decode_feedback`, for the simulated arm."""
    scales = np.array([POSITION_SCALE, VELOCITY_SCALE, EFFORT_SCALE])
    return _to_counts(np.column_stack([position, velocity, effort]), scales).tobytes() + FEEDBACK_FOOTER


def decode_status(data: bytes) -> tuple[int, ...]:
    """Status words of the seven groups from 0x054. The eighth word of the frame has no known meaning."""
    if len(data) != 16:
        raise ProtocolError(f"status has 16 bytes, got {len(data)}")
    return struct.unpack(">8H", data)[:N_GROUPS]


def encode_status(words: tuple[int, ...]) -> bytes:
    """The arm's side of `decode_status`, for the simulated arm."""
    return struct.pack(">8H", *words, 0)


def describe_status(word: int) -> str:
    """The known bits of a status word in plain words."""
    names = [b.name.lower().replace("_", " ") for b in StatusBit if word & b and b.name]
    rest = word & ~int(StatusBit.DISCONNECT | StatusBit.COMMAND_TIMEOUT | StatusBit.GRIPPER_FAULT)
    if rest:
        names.append(f"unknown 0x{rest:04x}")
    return ", ".join(names) or "ok"
