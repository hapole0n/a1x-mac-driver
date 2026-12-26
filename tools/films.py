"""Films of the simulation: python tools/films.py [banner] [pick] [cable] [--mp4 FOLDER]

Every film is a run of the driver against the simulated arm. The pictures show the angles that the arm really had in it.
"""

from __future__ import annotations

import subprocess
import sys
from collections import deque
from dataclasses import dataclass, field
from pathlib import Path

import film
import numpy as np
from draw import GOLD, Camera, ghost, scene  # sets the path to the drawing kit as well
from okna import BLACK, GREEN, GRID, NAVY, RED, SCOPE, SHADOW, WHITE, Box, Screen

from a1x.kinematics import Kinematics
from a1x.limits import SafetyConfig
from a1x.sim import Rig
from a1x.sim.demo import FROM, TO, pick_and_place
from a1x.state import State

ROOT = Path(__file__).resolve().parent.parent
ASSETS = ROOT / "docs" / "assets"
JOINT = [(90, 170, 255), (242, 178, 51), (46, 230, 110), (255, 120, 90), (210, 130, 255), (120, 230, 230)]
PLACES = [((FROM[0], FROM[1]), GOLD), ((TO[0], TO[1]), GREEN)]


@dataclass
class Shot:
    """What one picture needs."""

    t: float
    q: np.ndarray
    target: np.ndarray | None
    opening: float
    state: State
    effort: np.ndarray
    age: float
    lines: list = field(default_factory=list)
    cube: np.ndarray | None = None
    turn: float = 0.0
    text: str = ""


class Camcorder:
    """Keeps shots of a rig. `every` is the time between two of them in s and may change during the run."""

    def __init__(self, every: float):
        self.every, self.next, self.shots = every, 0.0, []
        self.lines: deque = deque(maxlen=9)
        self.shown = 0

    def frame(self, t, way, frame) -> None:
        self.lines.append((way, frame.id, len(frame.data), frame.data[:9].hex().upper()))

    def look(self, rig: Rig, cube=None, turn=0.0, text="") -> None:
        if rig.now < self.next - 1e-9:
            return
        self.next = rig.now + self.every
        c, d = rig.driver.config, rig.driver
        opening = float(np.clip((c.gripper_closed - rig.arm.gripper) / (c.gripper_closed - c.gripper_open), 0, 1))
        self.shots.append(
            Shot(rig.now, rig.arm.q.copy(), d.target, opening, d.state, d.joints.effort.copy(), rig.now - d.joints.time,
                 list(self.lines), cube, turn, text)
        )  # fmt: skip


def run_demo(every: float) -> list[Shot]:
    cam, kin = Camcorder(every), Kinematics()
    grab = []

    def on_step(rig, demo) -> None:
        if rig.driver.record is None:
            rig.driver.record = cam.frame
        pose = kin.fk(rig.arm.q)
        holding = demo.events and demo.events[-1][1] == "the cube is held"
        if holding or grab:
            angle = np.arctan2(pose[1, 1], pose[0, 1])
            if holding:
                grab[:] = [angle]
        turn = grab[0] if grab else np.arctan2(FROM[1], FROM[0])
        cam.look(rig, demo.cube.copy(), turn, demo.events[-1][1] if demo.events else "waiting for the first angles")

    pick_and_place(after=0.8, on_step=on_step)
    return cam.shots


def log_window(s: Screen, b: Box, shot: Shot) -> None:
    s.sunken(b, BLACK)
    n = (b.h - 6) // 13
    for i, (way, ident, size, data) in enumerate(shot.lines[-n:]):
        color = GREEN if way == "R" else GOLD
        s.text(b.x + 6, b.y + 2 + i * 13, f"{way} {ident:03X} [{size:2}] {data}", "term", color)


def bars(s: Screen, b: Box, shot: Shot) -> None:
    """Angles of the joints between their limits."""
    model = Kinematics().model
    h = b.h // 6
    for i in range(6):
        y = b.y + i * h
        s.text(b.x, y, f"J{i + 1}", "small")
        r = Box(b.x + 20, y + 1, b.w - 74, h - 4)
        s.sunken(r, WHITE)
        x = r.x + 2 + (r.w - 4) * (shot.q[i] - model.lower[i]) / (model.upper[i] - model.lower[i])
        x = int(np.clip(x, r.x + 2, r.r - 6))
        if x > r.x + 2:
            s.rect(Box(r.x + 2, r.y + 2, x - r.x - 2, r.h - 4), (176, 190, 216))
        s.rect(Box(x, r.y + 2, 4, r.h - 4), NAVY)
        value = f"{np.rad2deg(shot.q[i]) + 0.0:.1f}".replace("-0.0", "0.0")
        s.text(b.r - 6 - s.width(value, "small"), y, value, "small")


def plot(s: Screen, b: Box, shots: list[Shot], upto: int, span: float) -> None:
    """Angles over time, the newest on the right."""
    s.scope_grid(b, 8, 6)
    now = shots[upto].t
    rows = [x for x in shots[: upto + 1] if x.t >= now - span]
    if len(rows) < 2:
        return
    t = np.array([x.t for x in rows])
    x = b.r - 2 - (now - t) / span * (b.w - 3)
    for i in range(6):
        y = b.y + b.h / 2 - np.rad2deg([r.q[i] for r in rows]) / 150.0 * (b.h / 2 - 2)
        s.d.line([(int(a), int(c)) for a, c in zip(x, y, strict=True)], fill=JOINT[i])


def legend(s: Screen, x: int, y: int) -> None:
    for i in range(6):
        s.rect(Box(x + i * 38, y + 3, 8, 8), JOINT[i])
        s.text(x + 11 + i * 38, y, f"J{i + 1}", "small")


def lamp(s: Screen, x: int, y: int, color: tuple, text: str) -> None:
    s.d.ellipse([x, y, x + 10, y + 10], fill=color, outline=BLACK)
    s.text(x + 16, y - 1, text, "ui")


COLOR = {State.ENABLED: (46, 200, 90), State.MONITORING: (90, 170, 255), State.FAULT: RED, State.IDLE: SHADOW}


def banner() -> list[Screen]:
    shots = run_demo(0.4)
    base = Screen(840, 280)
    c = base.window(
        8, 10, 270, 236, "a1x-mac-driver", "robot", menu=["File", "View", "Help"], status="Simulated arm in this film"
    )
    base.text(c.x + 8, c.y + 2, "Galaxea A1X", "h1s", NAVY)
    base.lines(
        c.x + 9,
        c.y + 44,
        ["Driver for macOS, no ROS.", "Tested on a simulated arm,", "the real one is next."],
        "lead",
        step=19,
    )
    for i, (icon, text) in enumerate(
        [
            ("plug", "CAN FD, 1 and 5 Mbit/s"),
            ("robot", "six joints and a gripper"),
            ("warning", "every frame is checked"),
        ]
    ):
        base.icon(icon, c.x + 9, c.b - 62 + i * 20, 16)
        base.text(c.x + 32, c.b - 60 + i * 20, text, "ui")
    out = []
    for shot in shots:
        s = base.copy()
        w = s.window(284, 16, 276, 230, "arm.sim", "robot", active=True)
        view = Box(w.x + 1, w.y + 1, w.w - 2, w.h - 2)
        cam = Camera(view, scale=290, centre=(0.12, 0.0, 0.25))
        scene(s, cam, shot.q, shot.opening, shot.cube, shot.turn, PLACES)
        w = s.window(566, 10, 266, 236, "bus.log", "term", active=False)
        log_window(s, Box(w.x + 1, w.y + 1, w.w - 2, 98), shot)
        bars(s, Box(w.x + 5, w.y + 106, w.w - 8, 102), shot)
        s.taskbar(
            [("robot", "a1x-mac-driver"), ("robot", "arm.sim"), ("term", "bus.log")], f"{shot.t:04.1f} s", active=1
        )
        out.append(s)
    return out


def pick() -> list[Screen]:
    shots = run_demo(0.2)
    out = []
    for i, shot in enumerate(shots):
        s = Screen(760, 420)
        w = s.window(8, 8, 480, 404, "arm.sim, twice as fast", "robot", status=[f"{shot.t:5.1f} s", shot.text])
        view = Box(w.x + 1, w.y + 1, w.w - 2, w.h - 2)
        scene(s, Camera(view, scale=470, centre=(0.13, 0.0, 0.24)), shot.q, shot.opening, shot.cube, shot.turn, PLACES)
        w = s.window(496, 8, 256, 232, "angles", "scope", active=False)
        plot(s, Box(w.x + 1, w.y + 1, w.w - 2, w.h - 20), shots, i, 12.0)
        legend(s, w.x + 8, w.b - 15)
        w = s.window(496, 248, 256, 164, "bus.log", "term", active=False)
        log_window(s, Box(w.x + 1, w.y + 1, w.w - 2, w.h - 26), shot)
        lamp(s, w.x + 6, w.b - 17, COLOR[shot.state], shot.state.value)
        out.append(s)
    return out


def cable() -> tuple[list[Screen], list[int]]:
    """Normal speed, then ten times slower around the moment when the cable is pulled, then normal again."""
    start, goal = np.deg2rad([-50.0, 55.0, -75.0, 30.0, 0.0, 0.0]), np.deg2rad([70.0, 85.0, -80.0, 50.0, 0.0, 0.0])
    cam = Camcorder(0.1)
    ms, slow, pulled, back = [], [], [None], [None]
    with Rig(SafetyConfig(max_speed=0.5), q=start, record=cam.frame) as rig:
        rig.start()

        def look() -> None:
            n = len(cam.shots)
            cam.look(rig)
            if len(cam.shots) > n:
                ms.append(100)
                slow.append(cam.every < 0.01)

        cam.next = rig.now
        rig.on_step = look
        rig.driver.move(goal)
        rig.run(2.4)
        cam.every = 0.005
        cam.next = 0.0
        rig.run(0.02)
        rig.arm.plugged, pulled[0] = False, rig.now
        rig.run(0.085)
        cam.every = 0.1
        rig.run(1.6)
        rig.arm.plugged, back[0] = True, rig.now
        rig.run(1.8)
    shots, out = cam.shots, []
    for i, shot in enumerate(shots):
        s = Screen(760, 420)
        name = "arm.sim, 20 times slower" if slow[i] else "arm.sim"
        w = s.window(
            8, 8, 480, 404, name, "robot", status=[f"{shot.t:6.3f} s", "the bright line is the target of the driver"]
        )
        view = Box(w.x + 1, w.y + 1, w.w - 2, w.h - 2)
        eye = Camera(view, scale=440, centre=(0.1, 0.0, 0.26))
        scene(s, eye, shot.q, 0.1)
        if shot.target is not None:
            ghost(s, eye, shot.target, GREEN)
        w = s.window(496, 8, 256, 246, "bus", "plug", active=False)
        out_now = shot.t > pulled[0] and shot.t <= back[0]
        lamp(s, w.x + 8, w.y + 8, RED if out_now else (46, 200, 90), "cable pulled" if out_now else "cable in")
        lamp(s, w.x + 118, w.y + 8, COLOR[shot.state], shot.state.value)
        s.text(w.x + 8, w.y + 30, "time since the last angles", "ui")
        clock = f"{shot.age * 1000:4.0f} ms" if shot.age < 1 else f"{shot.age:4.1f} s"
        s.sunken(Box(w.x + 8, w.y + 48, 120, 36), BLACK)
        s.text(w.x + 16, w.y + 48, clock, "term2", GREEN if shot.age <= 0.05 else RED)
        s.text(w.x + 138, w.y + 58, "limit 50 ms", "ui")
        log_window(s, Box(w.x + 6, w.y + 94, w.w - 12, 120), shot)
        w = s.window(496, 262, 256, 150, "J1", "scope", active=False)
        p = Box(w.x + 1, w.y + 1, w.w - 2, w.h - 2)
        s.scope_grid(p, 8, 4, SCOPE, GRID)
        rows = [r for r in shots[: i + 1] if r.t > shots[0].t]
        span = shots[-1].t - shots[0].t
        for pick_value, color in (
            (lambda r: r.q[0], JOINT[0]),
            (lambda r: None if r.target is None else r.target[0], GREEN),
        ):
            pts = [(p.x + 2 + int((r.t - shots[0].t) / span * (p.w - 5)), pick_value(r)) for r in rows]
            pts = [(x, p.b - 6 - int((np.rad2deg(v) + 52) / 80 * (p.h - 12))) for x, v in pts if v is not None]
            if len(pts) > 1:
                s.d.line(pts, fill=color, width=1)
        if shot.t > pulled[0]:
            x = p.x + 2 + int((pulled[0] - shots[0].t) / span * (p.w - 5))
            s.d.line([(x, p.y), (x, p.b)], fill=RED)
        if shot.state is State.FAULT:
            again = shot.t > back[0] + 0.3
            d = s.window(96, 274, 304, 108, "a1x", "warning")
            s.icon("info" if again else "error", d.x + 12, d.y + 12, 32)
            text = (
                ["The cable is back.", "Nothing moves until reset()."]
                if again
                else ["No angles from the arm for 55 ms.", "Stopped. No more frames are sent."]
            )
            s.lines(d.x + 56, d.y + 14, text, "ui", step=17)
            s.button(Box(d.x + 112, d.b - 28, 74, 22), "OK")
        out.append(s)
    ms[-1] = 1500
    return out, ms


def mp4(shots: list[Screen], ms: list[int], path: Path) -> None:
    """The same film for the release, H.264, without sound and metadata."""
    path.parent.mkdir(parents=True, exist_ok=True)
    w, h = shots[0].w * 2, shots[0].h * 2
    cmd = [
        "ffmpeg",
        "-v",
        "error",
        "-y",
        "-f",
        "rawvideo",
        "-pix_fmt",
        "rgb24",
        "-s",
        f"{w}x{h}",
        "-r",
        "20",
        "-i",
        "-",
        "-an",
    ]
    cmd += [
        "-c:v",
        "libx264",
        "-crf",
        "18",
        "-pix_fmt",
        "yuv420p",
        "-map_metadata",
        "-1",
        "-movflags",
        "+faststart",
        str(path),
    ]
    pipe = subprocess.Popen(cmd, stdin=subprocess.PIPE)
    for s, t in zip(shots, ms, strict=True):
        pipe.stdin.write(s.big(2).tobytes() * max(1, round(t / 50)))
    pipe.stdin.close()
    if pipe.wait():
        raise SystemExit("ffmpeg failed")


def main(args: list[str]) -> None:
    folder = None
    if "--mp4" in args:
        i = args.index("--mp4")
        folder = Path(args[i + 1])
        args = args[:i] + args[i + 2 :]
    for name in args or ["banner", "pick", "cable"]:
        made = {"banner": banner, "pick": pick, "cable": cable}[name]()
        shots, ms = made if isinstance(made, tuple) else (made, [100] * (len(made) - 1) + [1200])
        file = {"banner": "banner.gif", "pick": "pick_and_place.gif", "cable": "pulled_cable.gif"}[name]
        colors, _, size = film.save_gif(shots, ASSETS / file, ms)
        print(f"{file}: {len(shots)} pictures, {colors} colours, {size / 1e6:.2f} MB", flush=True)
        if folder:
            mp4(shots, ms, folder / f"a1x_{Path(file).stem}.mp4")


if __name__ == "__main__":
    main(sys.argv[1:])
