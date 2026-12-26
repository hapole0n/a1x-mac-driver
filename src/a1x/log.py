"""Sessions on disk: every frame in the format of candump, which can-utils, SavvyCAN and python-can can read."""

from __future__ import annotations

import re
from collections.abc import Iterator
from pathlib import Path

from a1x.driver import Driver
from a1x.limits import SafetyConfig
from a1x.transport import Frame, ReadOnlyError, pad

_LINE = re.compile(r"^\((\d+\.\d+)\)\s+(\S+)\s+([0-9A-Fa-f]{3})(##[0-9A-Fa-f]|#)([0-9A-Fa-f]*)(?:\s+([RT]))?\s*$")


def to_line(time: float, direction: str, frame: Frame, channel: str = "a1x") -> str:
    """One line: time, bus, identifier, data, R (received) or T (sent). FD frames have ## and a flag (1: fast data)."""
    if frame.fd:
        return f"({time:.6f}) {channel} {frame.id:03X}##1{pad(frame.data).hex().upper()} {direction}"
    return f"({time:.6f}) {channel} {frame.id:03X}#{frame.data.hex().upper()} {direction}"


def from_line(line: str) -> tuple[float, str, Frame]:
    """The opposite of `to_line`."""
    m = _LINE.match(line)
    if not m:
        raise ValueError(f"not a line of candump: {line.strip()[:60]}")
    return float(m[1]), m[6] or "R", Frame(int(m[3], 16), bytes.fromhex(m[5]), m[4] != "#")


def read(path: Path) -> Iterator[tuple[float, str, Frame]]:
    """All frames of a file."""
    with Path(path).open(encoding="ascii") as f:
        for line in f:
            if line.strip():
                yield from_line(line)


class Recorder:
    """Writes frames into `folder/bus.log` and sentences into `folder/events.txt`. `start` is the time at clock 0."""

    def __init__(self, folder: Path, start: float) -> None:
        self.folder, self.start = Path(folder), start
        self.folder.mkdir(parents=True, exist_ok=True)
        self._bus = (self.folder / "bus.log").open("a", encoding="ascii", newline="\n")
        self._events = (self.folder / "events.txt").open("a", encoding="utf-8", newline="\n")

    def frame(self, now: float, direction: str, frame: Frame) -> None:
        """Callback for `Driver(record=...)`."""
        self._bus.write(to_line(self.start + now, direction, frame) + "\n")

    def event(self, now: float, text: str) -> None:
        """One sentence with a time, at once on the disk."""
        self._events.write(f"{now:9.3f}  {text}\n")
        self._events.flush()

    def close(self) -> None:
        """Closes both files."""
        try:
            self._bus.close()
        finally:
            self._events.close()


class ReplayTransport:
    """Gives recorded frames to the driver at their time. Sending is impossible."""

    name = "replay"

    def __init__(self, frames: Iterator[tuple[float, str, Frame]]) -> None:
        self.read_only = True
        self.now = 0.0
        self.finished = False
        self._frames = ((t, f) for t, way, f in frames if way == "R")
        self._first: float | None = None
        self._next = next(self._frames, None)
        if self._next:
            self._first = self._next[0]

    def send(self, frame: Frame) -> None:
        """Always refuses."""
        raise ReadOnlyError("a replay cannot send")

    def receive(self) -> Frame | None:
        """The next frame whose time has come."""
        if self._next is None or self._first is None:
            self.finished = True
            return None
        if self._next[0] - self._first > self.now:
            return None
        frame = self._next[1]
        self._next = next(self._frames, None)
        return frame

    def discard(self) -> bool:
        """Nothing can wait here."""
        return True

    def close(self) -> None:
        """Nothing to close."""


def replay(path: Path, config: SafetyConfig | None = None, period: float = 0.005) -> Iterator[tuple[float, Driver]]:
    """Runs a recording through a driver that only listens. Yields the time and the driver after every step."""
    transport = ReplayTransport(read(path))
    driver = Driver(transport, config)
    driver.connect()
    while not transport.finished:
        driver.step(transport.now)
        yield transport.now, driver
        transport.now += period
