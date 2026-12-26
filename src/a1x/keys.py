"""The dead man's switch of the command line: the space bar has to be held down."""

from __future__ import annotations

import os
import select
import sys
import termios
import time
import tty

FIRST = 0.6  # a keyboard waits about this long before it begins to repeat a key
REPEAT = 0.2


class SpaceBar:
    """`held()` is true while the space bar is down. A terminal only shows repeated letters, so it counts those."""

    def __init__(self) -> None:
        if not sys.stdin.isatty():
            raise RuntimeError("the dead man's switch needs a terminal with a keyboard")
        self._until = 0.0
        self.quit = False

    def __enter__(self) -> SpaceBar:
        self._old = termios.tcgetattr(sys.stdin)
        tty.setcbreak(sys.stdin)
        return self

    def __exit__(self, *_: object) -> None:
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, self._old)

    def held(self) -> bool:
        """Reads the keyboard. Any other key means stop."""
        while select.select([sys.stdin], [], [], 0.0)[0]:
            now = time.monotonic()
            if set(os.read(sys.stdin.fileno(), 64)) == {32}:
                self._until = now + (REPEAT if now < self._until else FIRST)
            else:
                self.quit, self._until = True, 0.0
        return not self.quit and time.monotonic() < self._until
