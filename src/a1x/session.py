"""The driver in real time: one thread calls it 200 times a second."""

from __future__ import annotations

import threading
import time
from collections.abc import Callable
from pathlib import Path

import numpy as np

from a1x.driver import Driver
from a1x.limits import SafetyConfig
from a1x.log import Recorder
from a1x.sim.arm import SimArm
from a1x.sim.rig import Rig
from a1x.state import State, StateError
from a1x.transport import open_transport

PERIOD = 0.005


class Session:
    """An arm that a program can use. `spec` names the bus, "sim" is the simulated arm.

    with Session("sim") as arm:
        arm.enable(i_understand_the_risk=True)
        arm.move([0, 40, -60, 0, 0, 0], hold=lambda: True)
    """

    def __init__(self, spec: str, config: SafetyConfig | None = None, folder: Path | None = None) -> None:
        self.simulated: SimArm | None = None
        self.recorder = Recorder(folder, time.time()) if folder else None
        record = self.recorder.frame if self.recorder else None
        if spec == "sim":
            rig = Rig(config, record=record)
            self.driver, self.simulated = rig.driver, rig.arm
        else:
            self.driver = Driver(open_transport(spec), config, record=record)
        self.late = 0
        self.steps = 0
        self._now = 0.0
        self._error: BaseException | None = None
        self._said: tuple[State, str] | None = None
        self._lock = threading.RLock()
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._loop, name="a1x", daemon=True)

    def __enter__(self) -> Session:
        with self._lock:
            self.driver.connect()
        self._thread.start()
        return self

    def __exit__(self, *_: object) -> None:
        if self.driver.state is State.ENABLED and self._thread.is_alive():
            with self._lock:
                self.driver.disable()
            self.wait(lambda: self.driver.state is not State.ENABLED, 2.0)
        self._stop.set()
        self._thread.join(timeout=2.0)
        self.driver.close()
        if self.simulated:
            self.simulated.transport.close()
        if self.recorder:
            self.recorder.close()

    def _loop(self) -> None:
        begin = due = time.perf_counter()
        try:
            while not self._stop.is_set():
                with self._lock:
                    # the simulated arm has a clock of its own, so a busy computer does not disturb it
                    self._now = self._now + PERIOD if self.simulated else time.perf_counter() - begin
                    if self.simulated:
                        self.simulated.tick(self._now)
                    self.driver.step(self._now)
                    self.steps += 1
                    self._note()
                due += PERIOD
                left = due - time.perf_counter()
                if left > 0.0:
                    time.sleep(left)
                else:
                    self.late += 1
                    due = time.perf_counter()
        except BaseException as e:  # the thread must not end in silence
            self._error = e

    def _note(self) -> None:
        now = (self.driver.state, str(self.driver.fault or ""))
        if self.recorder and now != self._said:
            self.recorder.event(self._now, now[0].value + (f", {now[1]}" if now[1] else ""))
        self._said = now

    def wait(self, condition: Callable[[], bool], timeout: float) -> bool:
        """Waits until a condition is true, looks every 5 ms."""
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if self._error:
                raise RuntimeError("the control loop has ended") from self._error
            with self._lock:
                if condition():
                    return True
            time.sleep(PERIOD)
        return False

    def listen(self, timeout: float = 2.0) -> np.ndarray:
        """Waits for the arm and returns its angles in degrees."""
        if not self.wait(lambda: self.driver.state is State.MONITORING, timeout):
            raise StateError("no angles from the arm: is it switched on, is the cable in, does the adapter know CAN FD")
        with self._lock:
            return np.rad2deg(self.driver.joints.position)

    def enable(self, *, i_understand_the_risk: bool = False, recover: bool = False) -> None:
        """`Driver.enable`, then waits until the arm confirms that it takes setpoints."""
        self.listen()
        self.wait(lambda: self.driver.steady, 0.5)  # if not, the driver says why it refuses
        with self._lock:
            self.driver.enable(i_understand_the_risk=i_understand_the_risk, recover=recover)
        self.wait(lambda: self.driver.ready or self.driver.state is State.FAULT, 6.0)
        if not self.driver.ready:
            raise StateError(f"the arm is not ready: {self.driver.fault}")

    def move(self, degrees: np.ndarray, hold: Callable[[], bool], speed: float | None = None) -> bool:
        """Moves to angles in degrees while `hold()` is true. True if the arm got there.

        `hold` is the dead man's switch, asked every 5 ms. If it stays false for two seconds, the move is given up.
        """
        with self._lock:
            self.driver.move(np.deg2rad(degrees), speed)
        released: float | None = None
        while True:
            with self._lock:
                if self.driver.state is not State.ENABLED:
                    return False
                if not self.driver.moving:
                    return released is None or released != np.inf
                if hold():
                    self.driver.press()
                    released = None if released != np.inf else released
                elif released is None:
                    released = self._now
                elif self._now - released > 2.0:
                    self.driver.stop()
                    released = np.inf
            time.sleep(PERIOD)

    def grip(self, opening: float, timeout: float = 5.0) -> None:
        """Moves the gripper and waits until it is there or holds something."""
        with self._lock:
            self.driver.grip(opening)
        c = self.driver.config
        goal = c.gripper_closed + opening * (c.gripper_open - c.gripper_closed)
        self.wait(lambda: self.driver.gripper_holds or abs(self.driver.joints.gripper - goal) < 0.05, timeout)
