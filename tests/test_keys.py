import os
import pty
import sys

import pytest

from a1x import keys


@pytest.fixture
def keyboard(monkeypatch):
    """A keyboard on a pseudo terminal and a clock that the test moves."""
    master, slave = pty.openpty()
    clock = [100.0]
    monkeypatch.setattr(keys.time, "monotonic", lambda: clock[0])
    with os.fdopen(slave) as stdin:
        monkeypatch.setattr(sys, "stdin", stdin)
        yield master, clock
    os.close(master)


def test_space_bar(keyboard):
    master, clock = keyboard
    with keys.SpaceBar() as bar:
        assert not bar.held()
        os.write(master, b" ")
        assert bar.held()
        clock[0] += 0.5  # the keyboard has not begun to repeat yet
        assert bar.held()
        os.write(master, b" ")
        assert bar.held()
        clock[0] += 0.21  # no more repeats: the key is up
        assert not bar.held()


def test_any_other_key_ends(keyboard):
    master, _ = keyboard
    with keys.SpaceBar() as bar:
        os.write(master, b" q")
        assert not bar.held()
        assert bar.quit
        os.write(master, b" ")
        assert not bar.held()


def test_needs_a_terminal(monkeypatch, tmp_path):
    f = tmp_path / "x"
    f.touch()
    with f.open() as stdin:
        monkeypatch.setattr(sys, "stdin", stdin)
        with pytest.raises(RuntimeError, match="terminal"):
            keys.SpaceBar()
