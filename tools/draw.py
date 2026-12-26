"""Draws the arm: own projection, flat faces with outlines of one pixel, sorted from far to near.

The shapes are simple boxes and tubes around the joints of the URDF. They are not the meshes of the vendor.
"""

from __future__ import annotations

import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent / "style"))
import itertools

from okna import Box, Screen

from a1x.kinematics import Kinematics

KIN = Kinematics()
LIGHT = np.array([0.35, 0.5, 0.79])
SILVER, NAVY, GOLD, RED = (206, 215, 231), (52, 62, 120), (242, 178, 51), (226, 60, 50)


def box(x: tuple, y: tuple, z: tuple) -> list[np.ndarray]:
    """Six faces of a box."""
    c = np.array([[a, b, d] for a in x for b in y for d in z], float)
    return [c[i] for i in ([0, 1, 3, 2], [4, 6, 7, 5], [0, 4, 5, 1], [2, 3, 7, 6], [0, 2, 6, 4], [1, 5, 7, 3])]


def tube(points: list, radii: list | float, sides: int = 8) -> list[np.ndarray]:
    """Faces of a tube along a line of points."""
    pts = np.array(points, float)
    radii = np.broadcast_to(radii, len(pts))
    rings = []
    for i, r in enumerate(radii):
        d = pts[min(i + 1, len(pts) - 1)] - pts[max(i - 1, 0)]
        d = d / np.linalg.norm(d)
        a = np.cross(d, [0.0, 1.0, 0.0] if abs(d[1]) < 0.9 else [1.0, 0.0, 0.0])
        a /= np.linalg.norm(a)
        b = np.cross(d, a)
        w = (np.arange(sides) + 0.5) * 2 * np.pi / sides
        rings.append(pts[i] + r * (np.outer(np.cos(w), a) + np.outer(np.sin(w), b)))
    faces = [rings[0][::-1], rings[-1]]
    for p, q in itertools.pairwise(rings):
        faces += [np.array([p[k], p[(k + 1) % sides], q[(k + 1) % sides], q[k]]) for k in range(sides)]
    return faces


Y = -0.0305  # the middle plane of the arm in the frames of links 2 to 4
BASE = [(tube([(0, 0, 0), (0, 0, 0.02)], 0.062, 12), NAVY), (tube([(0, 0, 0.02), (0, 0, 0.084)], 0.048, 12), SILVER)]
LINKS = [
    [
        (tube([(0, 0, 0), (0, 0, 0.03)], 0.046, 12), SILVER),
        (tube([(0, -0.044, 0.049), (0, 0.044, 0.049)], 0.036, 10), NAVY),
    ],
    [
        (tube([(0, Y, 0), (-0.05, Y, 0), (-0.25, Y, 0), (-0.3, Y, 0)], [0.036, 0.03, 0.027, 0.034]), SILVER),
        (tube([(-0.3, Y - 0.04, 0), (-0.3, Y + 0.04, 0)], 0.033, 10), NAVY),
    ],
    [
        (
            tube([(0, Y, 0), (0.03, Y, 0.055), (0.07, Y, 0.0755), (0.1747, Y, 0.0755)], [0.03, 0.029, 0.027, 0.026]),
            SILVER,
        )
    ],
    [
        (tube([(0, Y - 0.032, 0), (0, Y + 0.032, 0)], 0.029, 10), NAVY),
        (tube([(0, Y, 0), (0.035, Y, 0.045), (0.08, Y, 0.05)], [0.025, 0.026, 0.025]), SILVER),
    ],
    [
        (tube([(0, 0, 0.0), (0, 0, -0.04)], 0.023, 8), NAVY),
        (tube([(0, 0, -0.0405), (0.02, 0, -0.0405)], 0.02, 8), SILVER),
    ],
    [(tube([(0, 0, 0), (0.01, 0, 0)], 0.028, 8), NAVY), (box((0.01, 0.082), (-0.054, 0.054), (-0.026, 0.026)), SILVER)],
]


class Camera:
    """Looks at `centre` from an angle, with a little perspective. `scale` is pixels per metre at the centre."""

    def __init__(
        self, view: Box, turn: float = -52.0, tilt: float = 20.0, scale: float = 230.0, centre=(0.14, 0.0, 0.22)
    ):
        a, b = np.deg2rad([turn, tilt])
        self.right = np.array([-np.sin(a), np.cos(a), 0.0])
        self.back = np.array([np.cos(a) * np.cos(b), np.sin(a) * np.cos(b), np.sin(b)])
        self.up = np.cross(self.back, self.right)
        self.view, self.scale, self.centre = view, scale, np.array(centre, float)

    def __call__(self, points: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        d = np.atleast_2d(points) - self.centre
        depth = d @ self.back
        k = self.scale / (1.0 - depth / 2.4)
        x = self.view.x + self.view.w / 2 + (d @ self.right) * k
        y = self.view.y + self.view.h / 2 - (d @ self.up) * k
        return np.column_stack([x, y]), depth


def shade(color: tuple, normal: np.ndarray) -> tuple:
    k = 0.62 + 0.38 * abs(float(normal @ LIGHT))
    k = round(k * 6) / 6  # few shades, as on an old computer
    return tuple(int(c * k) for c in color)


def arm_faces(q: np.ndarray, opening: float) -> list[tuple[np.ndarray, tuple]]:
    rots, origins = KIN.frames(q)
    out = [(f, c) for faces, c in BASE for f in faces]
    gap = max(0.004, 0.1 * opening)
    fingers = [
        (box((0.082, 0.16), (side * gap / 2, side * (gap / 2 + 0.013)), (-0.012, 0.012)), NAVY) for side in (-1, 1)
    ]
    for i, parts in enumerate(LINKS):
        for faces, c in parts + (fingers if i == 5 else []):
            out += [(f @ rots[i].T + origins[i], c) for f in faces]
    return out


def ghost(s: Screen, cam: Camera, q: np.ndarray, color: tuple) -> None:
    """Only the line through the joints, for the target of the driver."""
    xy, _ = cam(KIN.points(q))
    pts = [tuple(np.round(p).astype(int)) for p in xy]
    s.d.line(pts, fill=color, width=1)
    for x, y in pts[1:]:
        s.d.rectangle([x - 1, y - 1, x + 1, y + 1], outline=color)


def scene(s: Screen, cam: Camera, q, opening=0.0, cube=None, cube_turn=0.0, places=(), ground=(14, 52, 60), hot=False):
    """Table with a grid, the arm, a cube. `places` are marks on the table, `hot` paints the arm red."""
    v = cam.view
    s.rect(v, (6, 24, 32))
    layer = Screen(v.w, v.h, (6, 24, 32))  # own canvas, so that nothing is drawn outside the window
    inner = Camera.__new__(Camera)
    inner.__dict__.update(cam.__dict__, view=Box(0, 0, v.w, v.h))
    for a in np.arange(-0.4, 0.601, 0.1):
        for line in ([(a, -0.4, 0), (a, 0.4, 0)], [(-0.4, min(a, 0.4), 0), (0.6, min(a, 0.4), 0)]):
            p, _ = inner(np.array(line))
            layer.d.line([tuple(p[0]), tuple(p[1])], fill=ground)
    for (x, y), color in places:
        r = 0.036
        p, _ = inner(
            np.array([(x - r, y - r, 0), (x + r, y - r, 0), (x + r, y + r, 0), (x - r, y + r, 0), (x - r, y - r, 0)])
        )
        layer.d.line([tuple(t) for t in p], fill=color)
    faces = arm_faces(np.asarray(q, float), opening)
    points = KIN.points(q)[1:] * [1, 1, 0]
    p, _ = inner(points)
    layer.d.line([tuple(t) for t in p], fill=(3, 12, 16), width=5)  # shadow
    if hot:
        faces = [(f, RED if c == SILVER else c) for f, c in faces]
    if cube is not None:
        h, (c, n) = 0.025, (np.cos(cube_turn), np.sin(cube_turn))
        turn = np.array([[c, -n, 0], [n, c, 0], [0, 0, 1]])
        faces += [(f @ turn.T + cube, GOLD) for f in box((-h, h), (-h, h), (-h, h))]
    rows = []
    for f, color in faces:
        xy, depth = inner(f)
        n = np.cross(f[1] - f[0], f[2] - f[1])
        size = np.linalg.norm(n)
        if size:
            rows.append((depth.mean(), xy, shade(color, n / size)))
    for _, xy, color in sorted(rows, key=lambda r: r[0]):
        pts = [tuple(t) for t in xy]
        layer.d.polygon(pts, fill=color, outline=tuple(int(c * 0.45) for c in color))
    s.im.paste(layer.im, (v.x, v.y))
