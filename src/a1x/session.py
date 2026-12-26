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
        arm.move([0, 40, -60, 0, 0, 0], hold=lambda: True)  # in the simulation: nobody holds a switch
    """

    def __init__(self, spec: str, config: SafetyConfig | None = None, folder: Path | None = None) -> None:
        self.simulated: SimArm | None = None
        self.recorder = Recorder(folder, time.time()) if folder else None
        self.recorder_failed = False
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
        try:
            with self._lock:
                leaving = self.driver.state is State.ENABLED and self._thread.is_alive()
                self.driver.disable()
            if leaving:
                self.wait(lambda: self.driver.state is not State.ENABLED, 3.0)
        finally:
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
        except BaseException as e:  # the thread must not end in silence, and nothing may be sent without it
            with self._lock:
                self._error = e
                self.driver.abort(f"{type(e).__name__}: {e}")

    def _note(self) -> None:
        now = (self.driver.state, str(self.driver.fault or ""))
        if self.recorder and not self.recorder_failed and now != self._said:
            try:
                self.recorder.event(self._now, now[0].value + (f", {now[1]}" if now[1] else ""))
            except (OSError, ValueError) as e:
                self.recorder_failed = True
                self.driver.recording_failed(e)
        self._said = now

    def _check_loop(self) -> None:
        """Raises if nobody calls the driver any more. A caller that waits would wait for ever."""
        if self._error or not self._thread.is_alive():
            raise RuntimeError(f"the control loop has ended: {self._error}") from self._error

    def wait(self, condition: Callable[[], bool], timeout: float) -> bool:
        """Waits until a condition is true, looks every 5 ms."""
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            with self._lock:
                self._check_loop()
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

    def enable(
        self,
        *,
        i_understand_the_risk: bool = False,
        recover: bool = False,
        cancel: Callable[[], bool] | None = None,
    ) -> None:
        """`Driver.enable`, then waits until the arm confirms that it takes setpoints.

        `cancel` is asked every 5 ms. When it is true, the driver goes quiet and this ends with an error.
        """
        self.listen()
        # if good angles do not come, the driver says why it refuses
        self.wait(lambda: self.driver.steady if recover else self.driver.alive, 0.5)
        with self._lock:
            self.driver.enable(i_understand_the_risk=i_understand_the_risk, recover=recover)

        def over() -> bool:
            return self.driver.ready or self.driver.state is not State.ENABLED

        self.wait(lambda: over() or (cancel is not None and cancel()), 6.0)
        if not self.driver.ready:
            with self._lock:
                self.driver.disable()
            self.wait(lambda: self.driver.state is not State.ENABLED, 3.0)
            raise StateError(f"the arm is not ready: {self.driver.fault or 'stopped before it was enabled'}")

    def move(self, degrees: np.ndarray, hold: Callable[[], bool], speed: float | None = None) -> bool:
        """Moves to angles in degrees while `hold()` is true. True if the arm got there.

        `hold` is the dead man's switch, asked every 5 ms. If it stays false for two seconds, the move is given up.
        """
        with self._lock:
            self.driver.move(np.deg2rad(degrees), speed)
        return self._while_held(lambda: self.driver.moving, hold)

    def grip(self, opening: float, hold: Callable[[], bool], timeout: float = 5.0) -> bool:
        """Moves the gripper while `hold()` is true. True if it got there or holds something.

        `hold` is the same dead man's switch as in `move`: a finger between the jaws is as bad as one under the arm.
        """
        with self._lock:
            self.driver.grip(opening)
        d, c = self.driver, self.driver.config
        goal = c.gripper_closed + opening * (c.gripper_open - c.gripper_closed)

        def there() -> bool:
            return d.gripper_holds or bool(abs(d.joints.gripper - goal) < 0.05)

        return self._while_held(lambda: not there(), hold, timeout) and there()

    def _while_held(self, busy: Callable[[], bool], hold: Callable[[], bool], timeout: float = np.inf) -> bool:
        """Passes the switch on to the driver until `busy()` ends. False after a fault, a release of 2 s, a timeout."""
        begin, released = self._now, None
        while True:
            asked = time.monotonic()
            held = hold()  # outside the lock: a slow answer must not stop the control loop
            held = held and time.monotonic() - asked < self.driver.config.deadman_timeout  # and is too old to count
            with self._lock:
                self._check_loop()
                if self.driver.state is not State.ENABLED:
                    return False
                if not busy():
                    return True
                if held:
                    self.driver.press()
                    released = None
                elif released is None:
                    released = self._now
                if (released is not None and self._now - released > 2.0) or self._now - begin > timeout:
                    self.driver.stop()
                    break
            time.sleep(PERIOD)
        self.wait(lambda: not self.driver.moving, 2.0)
        return False
