"""Charts and the diagram of the layers: python tools/charts.py"""

from __future__ import annotations

import json

import numpy as np
from films import ASSETS, ROOT  # sets the path to the drawing kit as well
from okna import BLACK, NAVY, RED, WHITE, Box, Screen
from wykres import okno, plt

from a1x.limits import SafetyConfig
from a1x.sim import Rig

AIR = np.deg2rad([0.0, 40.0, -60.0, 20.0, 0.0, 0.0])


def stops() -> None:
    """Way of the target and of the arm while the driver stops, for three reasons.

    Each run is one of the runs in results.json: the cable at another moment, the stuck joint the row J1.
    """

    def switch(rig):
        rig.pressing = False

    def cable(rig):
        rig.arm.plugged = False

    def stuck(rig):
        rig.arm.stuck = {0}

    fig, axes = plt.subplots(1, 3, figsize=(9.6, 3.3), sharey=True)
    titles = ("Space bar released", "Cable pulled", "J1 stuck")
    far, goal = np.deg2rad([90.0, 40.0, -60.0, 20.0, 0.0, 0.0]), np.deg2rad([30.0, 60.0, -80.0, 40.0, 20.0, -30.0])
    runs = ((switch, far, 2.0), (cable, far, 2.0), (stuck, goal, 1.0))
    for ax, title, (event, there, moment) in zip(axes, titles, runs, strict=True):
        with Rig(SafetyConfig(max_speed=0.5), q=AIR) as rig:
            rig.start()
            rig.driver.move(there)
            rows = []
            rig.on_step = lambda r=rig, k=rows: k.append(
                (
                    r.now,
                    np.nan if r.driver.target is None else r.driver.target[0],
                    r.arm.q[0],
                    r.driver.fault is not None,
                )
            )
            rig.run(moment)
            t0, q0 = rig.now, rig.arm.q[0]
            event(rig)
            rig.run(1.0)
        t, target, arm, fault = np.array(rows, float).T
        t = (t - t0) * 1000
        ax.plot(t, np.rad2deg(target - q0), color="#d02020", label="target", lw=2.6)
        ax.plot(t, np.rad2deg(arm - q0), color="#000080", label="arm", lw=1.6)
        ax.axvline(0, color="#808080", lw=1)
        if fault.any():
            at = t[np.argmax(fault > 0)]
            ax.axvline(at, color="#c47622", lw=1.4, ls="--")
            ax.text(at + 15, -7, f"driver stops\nafter {at:.0f} ms", color="#8a4d10", fontsize=9)
        ax.set(title=title, xlim=(-300, 1000), ylim=(-9, 18), xlabel="time in ms")
    axes[0].set_ylabel("J1, degrees from the event")
    axes[0].legend(loc="lower right")
    print(okno(fig, ASSETS / "stops.png", "Three ways to stop, simulated arm at 29 deg/s", "scope"))


def lost_frames() -> None:
    rows = json.loads((ROOT / "results.json").read_text(encoding="utf-8"))["lost_frames"]
    fig, ax = plt.subplots(figsize=(7.6, 3.0))
    x = np.arange(len(rows))
    done = [r["finished"] for r in rows]
    ax.bar(x, done, color="#008080", width=0.62, label="move finished")
    ax.bar(
        x,
        [r["runs"] - d for r, d in zip(rows, done, strict=True)],
        bottom=done,
        color="#d02020",
        width=0.62,
        label="driver stopped",
    )
    ax.set_xticks(x, [f"{r['lost'] * 100:.0f} %" for r in rows])
    ax.set(ylabel="runs of 12", xlabel="frames lost in each direction", ylim=(0, 15.5))
    ax.set_yticks([0, 4, 8, 12])
    ax.legend(ncols=2, loc="upper left")
    print(okno(fig, ASSETS / "lost_frames.png", "What happens when frames get lost, simulated arm", "chart"))


def layers() -> None:
    """The way of a setpoint from a program to the arm."""
    s = Screen(620, 330)
    w = s.window(
        8, 8, 604, 314, "layers", "notepad", status="Red: checks. Everything that leaves goes through the gate."
    )
    x, wide = w.x + 8, 404
    rows = [
        ("your program, a1x move, a1x monitor", "session.py, cli.py: 200 steps a second, space bar", None),
        ("driver", "driver.py: states, one step every 5 ms, watchdogs", "no angles 50 ms, stuck, overload"),
        ("trajectory", "trajectory.py: limited speed, acceleration and jerk", "soft start and soft stop"),
        ("codec", "protocol.py: angles to bytes", "no code that drops the arm"),
        ("gate", "limits.py: reads the bytes back before they leave", "limits, jumps, table, gains"),
        ("transport", "transport.py: python-can, read-only until enable", "read-only"),
    ]
    for i, (name, text, check) in enumerate(rows):
        b = Box(x, w.y + 6 + i * 38, wide, 32)
        s.raised(b)
        s.text(b.x + 8, b.y + 2, name, "uib", NAVY)
        s.text(b.x + 8, b.y + 16, text, "small")
        if i:
            s.d.line([(b.x + 370, b.y - 6), (b.x + 370, b.y)], fill=BLACK)
        if check:
            s.d.line([(b.r, b.y + 16), (b.r + 8, b.y + 16)], fill=RED)
            s.text(b.r + 12, b.y + 9, check, "small", RED)
    y = w.y + 6 + 6 * 38
    for k, (icon, name) in enumerate(
        (("robot", "real arm: PCAN-USB FD, slcan"), ("computer", "simulated arm: virtual bus"))
    ):
        b = Box(x + k * 206, y, 198, 26)
        s.sunken(b, WHITE)
        s.icon(icon, b.x + 5, b.y + 5, 16)
        s.text(b.x + 26, b.y + 7, name, "small")
        s.d.line([(b.x + 90, y - 6), (b.x + 90, y)], fill=BLACK)
    s.save(ASSETS / "layers.png")


if __name__ == "__main__":
    stops()
    lost_frames()
    layers()
