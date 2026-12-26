"""Forward and inverse kinematics of the A1X, in numpy. Lengths in metres, angles in radians."""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from a1x.model import FINGERTIP_M, N_JOINTS, Model, a1x


def rotation(axis: np.ndarray, angle: float) -> np.ndarray:
    """Rotation matrix about a unit axis (Rodrigues)."""
    x, y, z = axis
    k = np.array([[0.0, -z, y], [z, 0.0, -x], [-y, x, 0.0]])
    return np.eye(3) + np.sin(angle) * k + (1.0 - np.cos(angle)) * (k @ k)


def rotation_vector(r: np.ndarray) -> np.ndarray:
    """Axis times angle of a rotation matrix, stable near 0 and near pi."""
    v = np.array([r[2, 1] - r[1, 2], r[0, 2] - r[2, 0], r[1, 0] - r[0, 1]])
    s, c = np.linalg.norm(v) / 2.0, (np.trace(r) - 1.0) / 2.0
    angle = np.arctan2(s, c)
    if s > 1e-6:
        return v * angle / (2.0 * s)
    if c > 0.0:
        return v / 2.0
    b = (r + np.eye(3)) / 2.0  # half a turn: the axis is the column with the largest diagonal element
    i = int(np.argmax(np.diag(b)))
    return np.pi * b[:, i] / np.sqrt(b[i, i])


@dataclass(frozen=True)
class IkResult:
    """Answer of the inverse kinematics. Use `q` only if `ok`."""

    q: np.ndarray
    ok: bool
    position_error: float
    rotation_error: float
    iterations: int


class Kinematics:
    """Kinematics up to a point on the tool. The default tool point lies between the ends of the fingers."""

    def __init__(self, model: Model | None = None, tool: tuple[float, float, float] = (FINGERTIP_M, 0.0, 0.0)) -> None:
        self.model = model or a1x()
        self.tool = np.array(tool, float)
        self._origins = np.array([j.origin for j in self.model.joints])
        self._axes = np.array([j.axis for j in self.model.joints])

    def frames(self, q: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """Rotations (6, 3, 3) and origins (6, 3) of the six links in the frame of the base."""
        rot, pos = np.eye(3), np.zeros(3)
        rots, origins = np.empty((N_JOINTS, 3, 3)), np.empty((N_JOINTS, 3))
        for i in range(N_JOINTS):
            pos = pos + rot @ self._origins[i]
            rot = rot @ rotation(self._axes[i], float(q[i]))
            rots[i], origins[i] = rot, pos
        return rots, origins

    def fk(self, q: np.ndarray) -> np.ndarray:
        """Pose of the tool point as a 4x4 matrix."""
        rots, origins = self.frames(q)
        pose = np.eye(4)
        pose[:3, :3] = rots[-1]
        pose[:3, 3] = origins[-1] + rots[-1] @ self.tool
        return pose

    def fk_exponentials(self, q: np.ndarray) -> np.ndarray:
        """The same pose from the product of exponentials: screw axes of the zero pose, no frames of the links.

        A second way to the same answer. The tests compare both with each other and with MuJoCo.
        """
        pose = np.eye(4)
        for i in range(N_JOINTS):
            point = self._origins[: i + 1].sum(axis=0)
            r = rotation(self._axes[i], float(q[i]))
            step = np.eye(4)
            step[:3, :3] = r
            step[:3, 3] = point - r @ point
            pose = pose @ step
        home = np.eye(4)
        home[:3, 3] = self._origins.sum(axis=0) + self.tool
        return pose @ home

    def jacobian(self, q: np.ndarray) -> np.ndarray:
        """6x6 matrix from joint speeds to the speed of the tool point: rows 0 to 2 in m/s, 3 to 5 in rad/s."""
        rots, origins = self.frames(q)
        tip = origins[-1] + rots[-1] @ self.tool
        axes = np.einsum("ijk,ik->ij", rots, self._axes)
        return np.vstack([np.cross(axes, tip - origins).T, axes.T])

    def points(self, q: np.ndarray) -> np.ndarray:
        """Base, the six joints and the tool point, for drawings and for the check of the height above the table."""
        rots, origins = self.frames(q)
        return np.vstack([np.zeros(3), origins, origins[-1] + rots[-1] @ self.tool])

    def ik(
        self,
        pose: np.ndarray,
        seed: np.ndarray,
        *,
        margin: float = 0.0,
        position_tolerance: float = 1e-4,
        rotation_tolerance: float = 1e-3,
        iterations: int = 200,
        restarts: int = 12,
        random_seed: int = 0,
    ) -> IkResult:
        """Joint angles that put the tool point into `pose`, inside the limits less `margin`.

        Damped least squares from `seed`. If this ends in a local minimum, the search starts again from random poses.
        """
        low, high = self.model.lower + margin, self.model.upper - margin
        rng = np.random.default_rng(random_seed)
        q = np.clip(np.asarray(seed, float), low, high)
        best: IkResult | None = None
        total = 0
        for attempt in range(restarts + 1):
            if attempt:
                q = rng.uniform(low, high)
            for _ in range(iterations):
                total += 1
                now = self.fk(q)
                dp = pose[:3, 3] - now[:3, 3]
                dr = rotation_vector(pose[:3, :3] @ now[:3, :3].T)
                ep, er = float(np.linalg.norm(dp)), float(np.linalg.norm(dr))
                if best is None or ep + 0.1 * er < best.position_error + 0.1 * best.rotation_error:
                    ok = ep <= position_tolerance and er <= rotation_tolerance
                    best = IkResult(q.copy(), ok, ep, er, total)
                    if ok:
                        return best
                err = np.concatenate([dp, 0.3 * dr])
                jac = self.jacobian(q)
                jac[3:] *= 0.3
                damping = 1e-6 + 0.01 * float(err @ err)
                step = jac.T @ np.linalg.solve(jac @ jac.T + damping * np.eye(6), err)
                biggest = float(np.abs(step).max())
                q = np.clip(q + step * min(1.0, 0.3 / biggest if biggest else 1.0), low, high)
        assert best is not None
        return IkResult(best.q, best.ok, best.position_error, best.rotation_error, total)
