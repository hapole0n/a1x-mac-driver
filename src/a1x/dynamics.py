"""Weight and inertia of the arm from the masses in the URDF. Only the simulated arm uses this, not the driver."""

from __future__ import annotations

import numpy as np

from a1x.kinematics import Kinematics
from a1x.model import N_JOINTS

GRAVITY = np.array([0.0, 0.0, -9.81])


class Dynamics:
    """Gravity torques and the mass matrix. Coriolis and centrifugal terms are left out: the arm is driven slowly."""

    def __init__(self, kinematics: Kinematics | None = None) -> None:
        self.kin = kinematics or Kinematics()
        bodies = self.kin.model.bodies
        self._joint = np.array([b.joint for b in bodies])
        self._mass = np.array([b.mass for b in bodies])
        self._com = np.array([b.com for b in bodies])
        self._inertia = np.array([b.inertia for b in bodies])
        self._moves = np.arange(N_JOINTS)[None, :] <= self._joint[:, None]  # joint k moves body b
        self._axes = np.array([j.axis for j in self.kin.model.joints])

    def terms(self, q: np.ndarray, payload: float = 0.0) -> tuple[np.ndarray, np.ndarray]:
        """Mass matrix (6, 6) in kg m2 and the torques (6,) in Nm that hold the arm still against gravity.

        `payload` is a point mass in kg at the tool point.
        """
        rots, origins = self.kin.frames(q)
        axes = np.einsum("ijk,ik->ij", rots, self._axes)
        r_body = rots[self._joint]
        com = origins[self._joint] + np.einsum("bij,bj->bi", r_body, self._com)
        lever = com[:, None, :] - origins[None, :, :]
        jv = np.cross(axes[None, :, :], lever) * self._moves[:, :, None]  # (bodies, joints, 3)
        jw = axes[None, :, :] * self._moves[:, :, None]
        inertia = np.einsum("bij,bjk,blk->bil", r_body, self._inertia, r_body)
        mass = np.einsum("b,bki,bli->kl", self._mass, jv, jv) + np.einsum("bki,bij,blj->kl", jw, inertia, jw)
        hold = -np.einsum("b,bki,i->k", self._mass, jv, GRAVITY)
        if payload:
            tip = origins[-1] + rots[-1] @ self.kin.tool
            jp = np.cross(axes, tip - origins)
            mass = mass + payload * jp @ jp.T
            hold = hold - payload * jp @ GRAVITY
        return mass, hold
