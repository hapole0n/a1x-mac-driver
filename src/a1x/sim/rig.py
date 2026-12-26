"""Driver and simulated arm on one virtual CAN bus, with a common clock that runs as fast as the computer can."""

from __future__ import annotations

import itertools
from collections.abc import Callable

import numpy as np

from a1x.driver import Driver
from a1x.limits import SafetyConfig
from a1x.sim.adapter import SimAdapter
from a1x.sim.arm import SimArm, SimConfig
from a1x.state import State
from a1x.transport import Frame, open_transport

PERIOD = 0.005
_names = itertools.count()


class Rig:
    """One step is 5 ms of simulated time: first the arm, then the driver."""

    def __init__(
        self,
        config: SafetyConfig | None = None,
        sim: SimConfig | None = None,
        q: np.ndarray | None = None,
        record: Callable[[float, str, Frame], None] | None = None,
    ) -> None:
        name = f"virtual:a1x-rig-{next(_names)}"
        self._ends = open_transport(name), open_transport(name)
        extra = {} if q is None else {"q": q}
        self.arm = SimArm(self._ends[0], sim or SimConfig(), **extra)
        self.adapter = SimAdapter(self._ends[1], self.arm)
        self.driver = Driver(self.adapter, config, record=record)
        self.now = 0.0
        self.pressing = True  # somebody holds the dead man's switch
        self.on_step: Callable[[], None] | None = None

    def step(self) -> None:
        """5 ms."""
        self.now += PERIOD
        self.arm.tick(self.now)
        if self.pressing:
            self.driver.press()
        self.driver.step(self.now)
        if self.on_step:
            self.on_step()

    def run(self, seconds: float, until: Callable[[], bool] | None = None) -> bool:
        """Runs for a time or until a condition is true. Tells whether the condition became true."""
        for _ in range(round(seconds / PERIOD)):
            self.step()
            if until and until():
                return True
        return until is None

    def start(self) -> None:
        """Connects, enables, waits until the arm confirms."""
        self.driver.connect()
        if not self.run(1.0, lambda: self.driver.state is State.MONITORING and self.driver.steady):
            raise RuntimeError("the arm does not answer")
        self.driver.enable(i_understand_the_risk=True)
        if not self.run(3.0, lambda: self.driver.ready):
            raise RuntimeError(f"not ready: {self.driver.fault}")

    def go(self, goal: np.ndarray, speed: float | None = None) -> bool:
        """Moves to `goal` and waits. False if the driver stopped on the way."""
        plan = self.driver.move(goal, speed)
        done = self.run(plan.duration + 3.0, lambda: not self.driver.moving or self.driver.state is not State.ENABLED)
        return done and self.driver.state is State.ENABLED

    def close(self) -> None:
        """Closes both ends of the bus."""
        self.driver.close()
        self.arm.transport.close()

    def __enter__(self) -> Rig:
        return self

    def __exit__(self, *_: object) -> None:
        self.close()
