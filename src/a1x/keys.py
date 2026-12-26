"""The dead man's switch of the command line: the space bar has to be held down."""

from __future__ import annotations

import os
import select
import signal
import sys
import termios
import time
import tty
from collections.abc import Iterator
from contextlib import contextmanager, suppress

FIRST = 0.6  # a keyboard waits about this long before it begins to repeat a key
REPEAT = 0.2
LATE = 0.2  # keys that may have waited longer than this in the terminal say nothing about the finger now


class SpaceBar:
    """`held()` is true while the space bar is down. A terminal only shows repeated letters, so it counts those.

    The terminal keeps what is typed until somebody reads it. A space bar from that store never counts as held, but any
    other key always ends, however old it is.
    """

    def __init__(self) -> None:
        if not sys.stdin.isatty():
            raise RuntimeError("the dead man's switch needs a terminal with a keyboard")
        self._until = 0.0
        self._last = -float("inf")  # when the last space was read
        self.quit = False

    def __enter__(self) -> SpaceBar:
        self._old = termios.tcgetattr(sys.stdin)
        tty.setcbreak(sys.stdin)  # throws away what was typed before
        # Ctrl+Z would freeze the program in the middle of a move, Ctrl+S its output. Here they are keys that end.
        mode = termios.tcgetattr(sys.stdin)
        mode[0] &= ~termios.IXON
        mode[3] &= ~termios.IEXTEN
        nothing = bytes([os.fpathconf(sys.stdin.fileno(), "PC_VDISABLE") & 0xFF])
        mode[6][termios.VSUSP] = mode[6][termios.VQUIT] = nothing
        termios.tcsetattr(sys.stdin, termios.TCSANOW, mode)
        self._looked = time.monotonic()
        return self

    def __exit__(self, *_: object) -> None:
        with suppress(termios.error, OSError, ValueError):  # the window may be closed
            termios.tcsetattr(sys.stdin, termios.TCSAFLUSH, self._old)  # the shell must not get the spaces

    def _read(self) -> float:
        now = time.monotonic()
        late, self._looked = now - self._looked > LATE, now
        while True:
            try:
                if not select.select([sys.stdin], [], [], 0.0)[0]:
                    break
                keys = os.read(sys.stdin.fileno(), 64)
            except (OSError, ValueError):
                keys = b""
            if not keys:  # the window is closed: it would answer "nothing" for ever
                self.quit = True
                break
            if set(keys) != {32}:
                self.quit = True
                continue
            self._last = now
            if not late:
                self._until = now + (REPEAT if now < self._until else FIRST)
        return now

    def held(self) -> bool:
        """Reads the keyboard. Any other key means stop."""
        now = self._read()
        return not self.quit and now < self._until

    def ended(self) -> bool:
        """Reads the keyboard. True after any key except the space bar, and when the window is closed."""
        self._read()
        return self.quit

    def free(self) -> bool:
        """Reads the keyboard. True if nothing has pressed the space bar for so long that it cannot be down."""
        return self._read() - self._last > FIRST


@contextmanager
def soft_end() -> Iterator[None]:
    """Ctrl+C, `kill` and a closed window become a KeyboardInterrupt, so the arm slows down before the program ends.

    Only the first one counts: a second Ctrl+C must not cut the soft stop short. Nothing helps against `kill -9`.
    """
    signals = (signal.SIGINT, signal.SIGTERM, signal.SIGHUP)

    def end(number: int, _frame: object) -> None:
        for s in signals:
            signal.signal(s, signal.SIG_IGN)
        raise KeyboardInterrupt(signal.Signals(number).name)

    old = {s: signal.signal(s, end) for s in signals}
    try:
        yield
    finally:
        for s, handler in old.items():
            signal.signal(s, handler)
