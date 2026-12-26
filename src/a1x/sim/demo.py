"""Pick and place with the simulated arm: a program that uses the driver as one would use it on the real arm."""

from __future__ import annotations

from collections.abc import Callable
from dataclasses import dataclass, field

import numpy as np

from a1x.kinematics import Kinematics
from a1x.limits import SafetyConfig
from a1x.sim.arm import SimConfig
from a1x.sim.rig import Rig
from a1x.state import State

CUBE = 0.04  # edge of the cube in m
FROM, TO = np.array([0.28, 0.16]), np.array([0.27, -0.18])
READY = np.deg2rad([0.0, 70.0, -85.0, 45.0, 0.0, 0.0])
CUBE_ANGLE = -0.75  # assumed angle of the gripper motor at which the jaws touch the cube


def looking_down(x: float, y: float, z: float) -> np.ndarray:
    """Pose with the fingers pointing at the table, turned with the direction to the base."""
    turn = np.arctan2(y, x)
    c, s = np.cos(turn), np.sin(turn)
    pose = np.eye(4)
    pose[:3, :3] = np.array([[0.0, -s, c], [0.0, c, s], [-1.0, 0.0, 0.0]])
    pose[:3, 3] = (x, y, z)
    return pose


@dataclass
class Demo:
    """What happened."""

    finished: bool = False
    events: list[tuple[float, str]] = field(default_factory=list)
    largest_lag_deg: float = 0.0
    cube: np.ndarray = field(default_factory=lambda: np.append(FROM, CUBE / 2))


def pick_and_place(
    pull_at: float | None = None,
    after: float = 1.0,
    speed: float = 0.5,
    sim: SimConfig | None = None,
    on_step: Callable[[Rig, Demo], None] | None = None,
) -> Demo:
    """Takes a cube on one side and puts it down on the other. `pull_at` pulls the cable at this time."""
    demo, kin = Demo(), Kinematics()
    with Rig(SafetyConfig(max_speed=speed), sim) as rig:
        held: list[np.ndarray] = []

        def watch() -> None:
            if pull_at is not None and rig.arm.plugged and rig.now >= pull_at:
                rig.arm.plugged = False
                demo.events.append((rig.now, "the cable is pulled"))
            if rig.driver.fault and not any("driver stops" in e[1] for e in demo.events):
                demo.events.append((rig.now, f"the driver stops, {rig.driver.fault}"))
            if held:
                pose = kin.fk(rig.arm.q)
                demo.cube = pose[:3, 3] + pose[:3, :3] @ held[0]
            if rig.driver.target is not None and rig.driver.state is State.ENABLED:
                lag = np.rad2deg(np.abs(rig.driver.target - rig.driver.joints.position).max())
                demo.largest_lag_deg = max(demo.largest_lag_deg, float(lag))
            if on_step:
                on_step(rig, demo)

        def say(text: str) -> None:
            demo.events.append((rig.now, text))

        def go(goal: np.ndarray) -> bool:
            return rig.go(goal)

        def grip(opening: float) -> bool:
            if not rig.driver.ready:
                return False
            rig.driver.grip(opening)
            end = rig.driver.config.gripper_closed * (1 - opening) + rig.driver.config.gripper_open * opening
            rig.run(4.0, lambda: rig.driver.gripper_holds or abs(rig.driver.joints.gripper - end) < 0.02)
            rig.run(0.2)
            return rig.driver.state is State.ENABLED

        rig.on_step = watch
        rig.start()
        say("the arm confirms that it takes setpoints")

        seed, poses = READY, {}
        for name, (x, y), z in (
            ("over", FROM, 0.13),
            ("at", FROM, 0.035),
            ("over there", TO, 0.13),
            ("at there", TO, 0.036),
        ):
            answer = kin.ik(looking_down(x, y, z), seed, margin=0.06)
            if not answer.ok:
                raise RuntimeError(f"no joint angles for the point {name}")
            poses[name] = seed = answer.q

        def steps() -> bool:
            if not (go(READY) and grip(1.0) and go(poses["over"]) and go(poses["at"])):
                return False
            say("the gripper closes")
            rig.arm.object_at = CUBE_ANGLE
            if not grip(0.0):
                return False
            pose = kin.fk(rig.arm.q)
            held.append(pose[:3, :3].T @ (demo.cube - pose[:3, 3]))
            say("the cube is held" if rig.driver.gripper_holds else "nothing between the jaws")
            if not (go(poses["over"]) and go(READY) and go(poses["over there"]) and go(poses["at there"])):
                return False
            held.clear()
            demo.cube[2] = CUBE / 2
            rig.arm.object_at = None
            if not grip(1.0):
                return False
            say("the cube stands on the other side")
            if not (go(poses["over there"]) and go(READY)):
                return False
            rig.driver.disable()
            return rig.run(2.0, lambda: rig.driver.state is State.MONITORING)

        demo.finished = steps()
        rig.run(after)
        say("done, the driver only listens" if demo.finished else "end of the simulation")
    return demo
