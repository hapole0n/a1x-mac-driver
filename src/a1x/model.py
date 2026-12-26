"""The A1X in numbers: joints, limits, masses. Everything is read from the URDF of the vendor (`data/a1x_model.json`)."""

from __future__ import annotations

import json
from dataclasses import dataclass
from functools import cache
from importlib import resources

import numpy as np

N_JOINTS = 6
#: Distance from the flange (`arm_link6`) to the ends of the fingers along x: 0.08165 to the gripper, 0.03689 to the
#: finger joint (both URDF), 0.0415 to the end of the finger mesh `gripper_finger_link1.STL` (measured in the mesh).
FINGERTIP_M = 0.08165 + 0.03689 + 0.0415


@dataclass(frozen=True)
class Joint:
    """One revolute joint: where it sits in the frame of its parent, its axis and its limits."""

    name: str
    origin: np.ndarray
    axis: np.ndarray
    lower: float
    upper: float
    effort: float
    velocity: float


@dataclass(frozen=True)
class Body:
    """A rigid body that moves with joint `joint` (0 to 5): mass, centre of mass and inertia in the frame of its link."""

    name: str
    joint: int
    mass: float
    com: np.ndarray
    inertia: np.ndarray


@dataclass(frozen=True)
class Model:
    """The whole arm. `bodies` includes the gripper and the fingers, which are fixed to the last link."""

    joints: tuple[Joint, ...]
    bodies: tuple[Body, ...]
    source: str

    @property
    def lower(self) -> np.ndarray:
        """Lower limits of the joints in rad."""
        return np.array([j.lower for j in self.joints])

    @property
    def upper(self) -> np.ndarray:
        """Upper limits of the joints in rad."""
        return np.array([j.upper for j in self.joints])

    @property
    def effort(self) -> np.ndarray:
        """Largest torque of the joints in Nm."""
        return np.array([j.effort for j in self.joints])


@cache
def a1x() -> Model:
    """The model of the A1X."""
    data = json.loads(resources.files("a1x").joinpath("data/a1x_model.json").read_text(encoding="utf-8"))
    joints: list[Joint] = []
    place = {"base_link": (-1, np.zeros(3))}  # link -> (joint that moves it, offset in the frame of that joint)
    for j in data["joints"]:
        origin = np.array(j["origin"])
        if j["type"] == "revolute":
            lim = j["limit"]
            joints.append(
                Joint(
                    j["name"],
                    origin,
                    np.array(j["axis"]),
                    lim["lower"],
                    lim["upper"],
                    lim["effort"],
                    lim["velocity"],
                )
            )
            place[j["child"]] = (len(joints) - 1, np.zeros(3))
        else:  # the gripper and the fingers: fixed for the dynamics
            parent, offset = place[j["parent"]]
            place[j["child"]] = (parent, offset + origin)
    bodies = []
    for link in data["links"]:
        moves, offset = place[link["name"]]
        if moves < 0:
            continue
        xx, xy, xz, yy, yz, zz = link["inertia"]
        inertia = np.array([[xx, xy, xz], [xy, yy, yz], [xz, yz, zz]])
        bodies.append(Body(link["name"], moves, link["mass"], np.array(link["com"]) + offset, inertia))
    return Model(tuple(joints), tuple(bodies), data["source"])
