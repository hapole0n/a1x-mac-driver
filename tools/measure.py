"""Makes results.json: python tools/measure.py (a few minutes on one core). All of it on the simulated arm."""

from __future__ import annotations

import json
import time
from pathlib import Path

import numpy as np

from a1x import protocol as p
from a1x.kinematics import Kinematics
from a1x.limits import Gate, GateError, SafetyConfig
from a1x.sim import Rig, SimConfig
from a1x.sim.demo import TO, pick_and_place
from a1x.state import State

ROOT = Path(__file__).resolve().parent.parent
AIR = np.deg2rad([0.0, 40.0, -60.0, 20.0, 0.0, 0.0])
GOAL = np.deg2rad([30.0, 60.0, -80.0, 40.0, 20.0, -30.0])
FAST = SafetyConfig(max_speed=0.5)


def kinematics() -> dict:
    rows = json.loads((ROOT / "tests/data/mujoco_reference.json").read_text(encoding="utf-8"))["poses"]
    flange, kin = Kinematics(tool=(0.0, 0.0, 0.0)), Kinematics()
    worst = max(np.linalg.norm(flange.fk(r["q"])[:3, 3] - r["position"]) for r in rows)
    rng = np.random.default_rng(11)
    ok, position, ms = 0, [], []
    for _ in range(300):
        pose = kin.fk(rng.uniform(kin.model.lower, kin.model.upper))
        t = time.perf_counter()
        answer = kin.ik(pose, AIR)
        ms.append((time.perf_counter() - t) * 1000)
        if answer.ok:
            ok += 1
            position.append(np.linalg.norm(kin.fk(answer.q)[:3, 3] - pose[:3, 3]) * 1000)
    return {
        "mujoco_poses": len(rows),
        "largest_difference_to_mujoco_mm": float(f"{worst * 1000:.1e}"),
        "ik_poses": 300,
        "ik_solved": ok,
        "ik_largest_position_error_mm": round(float(max(position)), 3),
        "ik_median_ms": round(float(np.median(ms)), 1),
    }


def gate() -> dict:
    """Random targets around the last one. What passes is checked with a second, simple test."""
    rng, c = np.random.default_rng(2), SafetyConfig()
    g = Gate(c)
    g.open(AIR)
    low, high = g.kinematics.model.lower + c.joint_margin, g.kinematics.model.upper - c.joint_margin
    last, passed, wrong, n = AIR, 0, 0, 100_000
    times = []
    for _ in range(n):
        q = last + rng.normal(0.0, 0.0012, 6)
        if rng.random() < 0.2:
            q[rng.integers(6)] += rng.normal(0.0, 1.0)
        data = p.encode_joints(np.clip(q, -6.5, 6.5))
        t = time.perf_counter()
        try:
            g.check(p.FrameId.JOINT_COMMAND, data, last)
        except GateError:
            continue
        times.append(time.perf_counter() - t)
        passed += 1
        real = p.decode_command(data)[:, 0]
        bad = np.any(real < low - 5e-4) or np.any(real > high + 5e-4) or np.abs(real - last).max() > 0.0018
        wrong += int(bad or g.height(real) < c.min_height - 2e-3)
        last = real
    return {"frames": n, "passed": passed, "passed_but_wrong": wrong, "median_check_us": round(np.median(times) * 1e6)}


def cable() -> dict:
    """The cable is pulled at 60 random moments of a move at 0.5 rad/s."""
    rng = np.random.default_rng(8)
    reaction, moved, sent = [], [], []
    for i in range(60):
        with Rig(FAST, SimConfig(seed=i), q=AIR) as rig:
            rig.start()
            plan = rig.driver.move(GOAL)
            rig.run(rng.uniform(0.3, plan.duration - 0.3))
            rig.arm.plugged = False
            pulled, there = rig.now, rig.arm.q.copy()
            rig.run(0.5, lambda r=rig: r.driver.state is State.FAULT)
            reaction.append((rig.driver.fault.time - pulled) * 1000)
            before = rig.driver.sent
            rig.run(1.0)
            sent.append(rig.driver.sent - before)
            moved.append(np.rad2deg(np.abs(rig.arm.q - there).max()))
    return {
        "runs": 60,
        "driver_stops_after_ms_max": round(max(reaction)),
        "arm_moves_on_deg_max": round(float(max(moved)), 2),
        "frames_sent_afterwards": int(sum(sent)),
    }


def loss() -> list[dict]:
    """A share of all frames gets lost, in both directions."""
    rows = []
    for share in (0.0, 0.05, 0.1, 0.2, 0.3, 0.4, 0.5, 0.6):
        done, off = 0, []
        for i in range(12):
            with Rig(FAST, SimConfig(seed=100 + i), q=AIR) as rig:
                rig.start()
                rig.arm.loss = share
                if rig.go(GOAL):
                    rig.run(0.3)
                    done += rig.driver.state is State.ENABLED
                    off.append(np.rad2deg(np.abs(rig.arm.q - GOAL).max()))
        rows.append(
            {"lost": share, "runs": 12, "finished": done, "final_error_deg": round(float(max(off)), 3) if off else None}
        )
    return rows


def stuck() -> list[dict]:
    """One joint after the other gets stuck in the middle of a move."""
    rows = []
    for joint in range(6):
        with Rig(FAST, q=AIR) as rig:
            rig.start()
            rig.driver.move(GOAL)
            rig.run(1.0)
            rig.arm.stuck = {joint}
            t = rig.now
            rig.run(5.0, lambda r=rig: r.driver.state is State.FAULT)
            fault = rig.driver.fault
            push = abs(rig.arm.torque[joint])
            rig.run(1.5)
            rows.append(
                {
                    "joint": f"J{joint + 1}",
                    "stopped_after_ms": round((fault.time - t) * 1000),
                    "reason": fault.reason.name.lower(),
                    "torque_then_nm": round(float(push), 1),
                    "torque_afterwards_nm": round(abs(float(rig.arm.torque[joint])), 1),
                }
            )
    return rows


def switch() -> dict:
    """The dead man's switch is let go at full speed."""
    with Rig(FAST, q=AIR) as rig:
        rig.start()
        rig.driver.move(np.deg2rad([90.0, 40.0, -60.0, 20.0, 0.0, 0.0]))
        rig.run(2.0)
        rig.pressing = False
        t, q = rig.now, rig.arm.q.copy()
        last, still = rig.driver.target, None
        while still is None:
            rig.step()
            if np.array_equal(rig.driver.target, last):
                still = rig.now
            last = rig.driver.target
        rig.run(0.5)
        way = float(np.rad2deg(rig.arm.q[0] - q[0]))
        return {"stops_after_ms": round((still - t) * 1000), "way_deg": round(way, 1)}


def step_time() -> dict:
    """How long one step of the driver takes on this computer."""
    with Rig(FAST, q=AIR) as rig:
        rig.start()
        rig.driver.move(GOAL)
        times, step = [], rig.driver.step

        def timed(now: float) -> None:
            t = time.perf_counter()
            step(now)
            times.append(time.perf_counter() - t)

        rig.driver.step = timed
        rig.run(2.0)
    return {"median_us": round(np.median(times) * 1e6), "budget_us": 5000}


def main() -> None:
    demo = pick_and_place(after=0.0)
    results = {
        "about": "all numbers come from the simulated arm, none from the real one",
        "pick_and_place": {
            "finished": demo.finished,
            "seconds": round(demo.events[-1][0], 1),
            "largest_lag_deg": round(demo.largest_lag_deg, 2),
            "cube_error_mm": round(float(np.linalg.norm(demo.cube[:2] - TO)) * 1000, 2),
        },
    }
    for name, job in (
        ("kinematics", kinematics),
        ("gate", gate),
        ("pulled_cable", cable),
        ("dead_mans_switch", switch),
        ("stuck_joint", stuck),
        ("lost_frames", loss),
        ("driver_step", step_time),
    ):
        results[name] = job()
        print(name, json.dumps(results[name]), flush=True)
    (ROOT / "results.json").write_text(json.dumps(results, indent=1) + "\n", encoding="utf-8", newline="\n")


if __name__ == "__main__":
    main()
