"""States of the driver and the reasons for a stop."""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum


class State(Enum):
    """What the driver is doing. Only ENABLED sends setpoints that can move the arm."""

    DISCONNECTED = "disconnected"
    IDLE = "idle"  # the bus is open, the arm has not been heard
    MONITORING = "monitoring"  # angles arrive, nothing is sent
    ENABLED = "enabled"  # setpoints are sent
    FAULT = "fault"  # stopped by a check, waits for reset()


class Reason(Enum):
    """Why the driver stopped by itself."""

    FEEDBACK_LOST = "no angles from the arm"
    FEEDBACK_FROZEN = "the arm repeats the same frame"
    FEEDBACK_WRONG = "angles that cannot be true"
    RECOVERY = "the arm could not be woken"
    STUCK = "a joint does not follow"
    OVERLOAD = "too much effort on a joint"
    STATUS = "the arm reports an error"
    DEAF = "the arm does not take commands"
    OTHER_WRITER = "another program sends commands"
    GATE = "a frame was refused by the gate"
    BUS = "error of the bus"
    STALL = "the control loop stood still"
    LOOP = "the control loop has ended"
    RECORDING = "the recording cannot be written"


ALLOWED = {
    State.DISCONNECTED: {State.IDLE},
    State.IDLE: {State.MONITORING, State.DISCONNECTED, State.FAULT},
    State.MONITORING: {State.IDLE, State.ENABLED, State.DISCONNECTED, State.FAULT},
    State.ENABLED: {State.MONITORING, State.FAULT, State.DISCONNECTED},
    State.FAULT: {State.IDLE, State.DISCONNECTED},
}


class StateError(RuntimeError):
    """The request does not fit the present state."""


@dataclass(frozen=True)
class Fault:
    """A stop: the reason, details for a person and the time of the driver in s."""

    reason: Reason
    detail: str
    time: float

    def __str__(self) -> str:
        return f"{self.reason.value}: {self.detail}" if self.detail else self.reason.value


class Machine:
    """Keeps the state and refuses steps that are not in `ALLOWED`."""

    def __init__(self) -> None:
        self.state = State.DISCONNECTED

    def to(self, new: State) -> None:
        """Goes to `new` or raises `StateError`."""
        if new is self.state:
            return
        if new not in ALLOWED[self.state]:
            raise StateError(f"cannot go from {self.state.value} to {new.value}")
        self.state = new
