"""The adapter between driver and simulated arm. Without a cable nobody confirms a frame, so frames wait in it."""

from __future__ import annotations

from collections import deque

from a1x.sim.arm import SimArm
from a1x.transport import CanTransport, Frame, ReadOnlyError


class SimAdapter:
    """A transport that keeps frames while the cable is out and sends them all at once when it is back."""

    def __init__(self, bus: CanTransport, arm: SimArm, *, can_discard: bool = True) -> None:
        self.bus, self.arm, self.can_discard = bus, arm, can_discard
        self.name = bus.name
        self.read_only = True
        self.waiting: deque[Frame] = deque()

    def _cable(self) -> None:
        """What has waited leaves as soon as the cable is in, whatever the driver wants by then."""
        while self.arm.plugged and self.waiting:
            self.bus.send(self.waiting.popleft())

    def send(self, frame: Frame) -> None:
        """Sends one frame, or keeps it if the cable is out."""
        if self.read_only:
            raise ReadOnlyError(f"{self.name} is read-only, 0x{frame.id:03x} was not sent")
        self.bus.read_only = False
        self.waiting.append(frame)
        self._cable()

    def receive(self) -> Frame | None:
        """The next frame of the arm."""
        self._cable()
        return self.bus.receive()

    def discard(self) -> bool:
        """Throws away what waits. With `can_discard=False` it cannot, like an adapter without such a command."""
        if self.can_discard:
            self.waiting.clear()
        return self.can_discard

    def close(self) -> None:
        """Closes the bus."""
        self.bus.close()
