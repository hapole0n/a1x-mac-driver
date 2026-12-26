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
        for _ in range(5):  # the keyboard has not begun to repeat yet
            clock[0] += 0.1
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


def test_a_space_that_has_waited_does_not_count(keyboard):
    """Typed while nobody was reading: the finger may have been gone for seconds."""
    master, clock = keyboard
    with keys.SpaceBar() as bar:
        os.write(master, b"     ")
        clock[0] += 1.0
        assert not bar.held()
        assert not bar.free()  # but the key could still be down
        clock[0] += 0.03
        os.write(master, b" ")
        assert bar.held()


def test_another_key_that_has_waited_still_ends(keyboard):
    master, clock = keyboard
    with keys.SpaceBar() as bar:
        os.write(master, b"  q  ")
        clock[0] += 5.0
        assert bar.ended()
        assert not bar.held()


def test_free_only_after_the_key_was_up_for_longer_than_a_keyboard_waits(keyboard):
    master, clock = keyboard
    with keys.SpaceBar() as bar:
        assert bar.free()
        os.write(master, b" ")
        for _ in range(6):
            assert not bar.free()
            clock[0] += 0.1
        clock[0] += 0.01
        assert bar.free()
        assert not bar.held()


@pytest.mark.parametrize("key", [b"\x1a", b"\x13", b"\x1c", b"\x16", b"\xc2\xa0", b"\x1b[A", b"\n"])
def test_control_keys_are_keys_that_end(keyboard, key):
    """Ctrl+Z, Ctrl+S, Ctrl+\\, Ctrl+V, Alt and space on a Mac, an arrow, Enter."""
    master, _ = keyboard
    with keys.SpaceBar() as bar:
        os.write(master, b" " + key)
        assert not bar.held()
        assert bar.quit


def test_a_closed_window_ends(monkeypatch):
    """The terminal then answers "nothing" for ever, and reading until it is empty would never come back."""
    ask, answer = keys.select.select, []

    def read(_fd, _n):
        answer.append(1)
        assert len(answer) < 3, "it would read for ever"
        return b""

    master, slave = pty.openpty()
    with os.fdopen(slave) as stdin:
        monkeypatch.setattr(sys, "stdin", stdin)
        with keys.SpaceBar() as bar:
            monkeypatch.setattr(keys.select, "select", lambda r, *_: (r, [], []))
            monkeypatch.setattr(keys.os, "read", read)
            assert not bar.held()
            assert bar.quit
            monkeypatch.setattr(keys.select, "select", ask)
    os.close(master)


def test_needs_a_terminal(monkeypatch, tmp_path):
    f = tmp_path / "x"
    f.touch()
    with f.open() as stdin:
        monkeypatch.setattr(sys, "stdin", stdin)
        with pytest.raises(RuntimeError, match="terminal"):
            keys.SpaceBar()
