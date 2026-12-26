"""`a1x move` as a process of its own on a pseudo terminal, with real keys and real signals."""

import fcntl
import os
import pty
import select
import signal
import subprocess
import sys
import termios
import time

import numpy as np
import pytest

from a1x import protocol as p
from a1x.log import read

START = """
import fcntl, sys, termios
fcntl.ioctl(0, termios.TIOCSCTTY, 0)
from a1x.cli import main
sys.exit(main(sys.argv[1:]))
"""


class Program:
    """The command, its window and its recording."""

    def __init__(self, folder, *words):
        self.folder = folder
        self.window, inside = pty.openpty()
        command = [sys.executable, "-c", START, "move", *words, "--log", str(folder)]
        self.process = subprocess.Popen(command, stdin=inside, stdout=inside, stderr=inside, start_new_session=True)
        os.close(inside)
        self.text = ""

    def look(self, seconds, *, press=b"", until=None, every=0.03):
        """Reads the window for a time or until a text is there. `press` is a key that is held down meanwhile."""
        end, due = time.monotonic() + seconds, 0.0
        while time.monotonic() < end:
            if press and time.monotonic() >= due:
                os.write(self.window, press)
                due = time.monotonic() + every
            if select.select([self.window], [], [], 0.01)[0]:
                try:
                    self.text += os.read(self.window, 4096).decode()
                except OSError:  # nobody has the window open any more
                    return until is None
            if until and until in self.text:
                return True
        return until is None

    def end(self, seconds=8.0):
        """Waits for the end of the process and returns the time that it took."""
        begin = time.monotonic()
        while self.process.poll() is None and time.monotonic() - begin < seconds:
            if self.window is not None:
                self.look(0.02)
            time.sleep(0.01)
        assert self.process.poll() is not None, f"still running after {seconds} s: {self.text[-300:]}"
        return time.monotonic() - begin

    def close_window(self):
        os.close(self.window)
        self.window = None

    def angles(self, way="R"):
        """J1 in degrees in every frame of the arm, or of the driver."""
        frame = {"R": (p.FrameId.FEEDBACK, p.decode_feedback), "T": (p.FrameId.JOINT_COMMAND, p.decode_command)}[way]
        frames = [frame[1](f.data) for _, w, f in read(self.folder / "bus.log") if w == way and f.id == frame[0]]
        return np.rad2deg([f.position[0] if way == "R" else f[0, 0] for f in frames])


@pytest.fixture
def start(tmp_path):
    running = []

    def begin(*words):
        running.append(Program(tmp_path / "session", *words))
        return running[-1]

    yield begin
    for program in running:
        if program.process.poll() is None:
            program.process.kill()
        program.process.wait()
        if program.window is not None:
            os.close(program.window)


def test_keys_from_before_the_line_do_not_move_the_arm(start):
    a1x = start("J1=30", "--speed", "0.2")
    assert a1x.look(10.0, press=b" ", until="ready")
    assert a1x.look(5.0, until="hold the space bar to move")
    a1x.look(2.5)
    os.write(a1x.window, b"q")
    assert a1x.end() < 3.0
    assert np.ptp(a1x.angles()) < 0.1
    assert a1x.process.returncode == 1


def test_a_space_bar_that_is_never_up_does_not_start_a_move(start):
    a1x = start("J1=30", "--speed", "0.2")
    assert a1x.look(10.0, press=b" ", until="let go of the space bar first")
    a1x.look(2.0, press=b" ")
    assert "hold the space bar to move" not in a1x.text
    assert a1x.look(3.0, until="hold the space bar to move")  # now it is up
    a1x.look(2.0, press=b" ")
    os.write(a1x.window, b"q")
    a1x.end()
    assert a1x.angles()[-1] > 3.0  # and a new press counts


def test_another_key_ends_after_the_space_bar_was_released(start):
    a1x = start("J1=30", "--speed", "0.2")
    assert a1x.look(10.0, until="hold the space bar to move")
    a1x.look(1.5, press=b" ")
    a1x.look(3.5)  # the move has been given up, the program waits for the next press
    assert a1x.process.poll() is None
    os.write(a1x.window, b"q")
    assert a1x.end() < 1.5


def test_another_key_while_the_arm_is_being_enabled_ends(start):
    a1x = start("J1=30")
    assert a1x.look(10.0, until="goal")
    os.write(a1x.window, b"q")
    assert a1x.end() < 2.0
    assert "hold the space bar" not in a1x.text
    assert "stopped before it was enabled" in a1x.text


@pytest.mark.parametrize("way", ["Ctrl+C", "Ctrl+C twice", "Ctrl+Z", "Ctrl+S", "kill", "window"])
def test_every_end_in_the_middle_of_a_move_is_a_soft_stop(start, way):
    a1x = start("J1=60", "--speed", "0.5")
    assert a1x.look(10.0, until="hold the space bar to move")
    a1x.look(2.0, press=b" ")
    if way == "kill":
        a1x.process.send_signal(signal.SIGTERM)
    elif way == "window":
        a1x.close_window()
    else:
        key = {"Ctrl+C": b"\x03", "Ctrl+C twice": b"\x03", "Ctrl+Z": b"\x1a", "Ctrl+S": b"\x13"}[way]
        os.write(a1x.window, key)
        if way == "Ctrl+C twice":
            time.sleep(0.15)
            os.write(a1x.window, key)
    assert a1x.end() < 5.0
    speed = np.diff(a1x.angles("T")) / 0.005
    assert speed.max() > 20.0
    assert abs(speed[-1]) < 3.0  # the target stood still before the driver went quiet
    assert "monitoring" in (a1x.folder / "events.txt").read_text().splitlines()[-1]


def test_the_terminal_is_as_before(tmp_path):
    from a1x.keys import SpaceBar

    window, inside = pty.openpty()
    old = sys.stdin
    try:
        with os.fdopen(inside) as sys.stdin:
            before = termios.tcgetattr(sys.stdin)
            with SpaceBar():
                assert termios.tcgetattr(sys.stdin) != before
                os.write(window, b"   ")
                time.sleep(0.05)
            assert termios.tcgetattr(sys.stdin) == before
            waiting = fcntl.ioctl(sys.stdin, termios.FIONREAD, b"\0" * 4)
            assert int.from_bytes(waiting, sys.byteorder) == 0  # the shell does not get the spaces
    finally:
        sys.stdin = old
        os.close(window)
