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
from a1x.transport import Frame, open_transport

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
    reaction, moved, sent, waited, left = [], [], [], [], 0
    for i in range(60):
        with Rig(FAST, SimConfig(seed=i), q=AIR) as rig:
            rig.start()
            plan = rig.driver.move(GOAL)
            rig.run(rng.uniform(0.3, plan.duration - 0.3))
            rig.arm.plugged = False
            pulled, there = rig.now, rig.arm.q.copy()
            waiting: list[int] = []
            rig.on_step = lambda r=rig, w=waiting: w.append(len(r.adapter.waiting))
            rig.run(0.5, lambda r=rig: r.driver.state is State.FAULT)
            waited.append(max(waiting))
            reaction.append((rig.driver.fault.time - pulled) * 1000)
            before = rig.driver.sent
            rig.run(1.0)
            sent.append(rig.driver.sent - before)
            moved.append(np.rad2deg(np.abs(rig.arm.q - there).max()))
            ear = open_transport(rig.adapter.name)
            rig.arm.plugged = True
            rig.run(0.5)
            while (frame := ear.receive()) is not None:
                left += frame.id in p.HOST_IDS
            ear.close()
    return {
        "runs": 60,
        "driver_stops_after_ms_max": round(max(reaction)),
        "arm_moves_on_deg_max": round(float(max(moved)), 2),
        "frames_sent_afterwards": int(sum(sent)),
        "frames_waiting_in_the_adapter_max": max(waited),
        "of_them_sent_after_plugging_in": left,
    }


def wrong_frames() -> dict:
    """One frame with random angles inside the limits, read instead of the real one. The switch is released."""
    rng, moved, refused = np.random.default_rng(21), [], 0
    for i in range(60):
        with Rig(FAST, SimConfig(seed=i), q=AIR) as rig:
            rig.start()
            rig.pressing = False
            rig.run(0.5)
            other = open_transport(rig.adapter.name)
            other.read_only = False
            model = rig.driver.kinematics.model
            q, there = rng.uniform(model.lower, model.upper), rig.arm.q.copy()
            rig.arm.loss = 1.0
            other.send(Frame(p.FrameId.FEEDBACK, p.encode_feedback(np.append(q, -1.0), np.zeros(7), np.zeros(7))))
            rig.step()
            rig.arm.loss = 0.0
            most = 0.0
            for _ in range(200):
                rig.step()
                most = max(most, float(np.rad2deg(np.abs(rig.arm.q - there).max())))
            moved.append(most)
            refused += rig.driver.tracker.refused
            other.close()
    return {"runs": 60, "refused": refused, "arm_moves_deg_max": round(max(moved), 3)}


def waking() -> dict:
    """An arm in the air is released, falls, and is woken where it lies. It reports its old pose until then."""
    rng, moved, speed, old, ready = np.random.default_rng(5), [], [], [], 0
    for i in range(12):
        start = AIR + rng.uniform(-0.3, 0.3, 6)
        with Rig(SafetyConfig(), SimConfig(seed=i), q=start) as rig:
            rig.driver.connect()
            rig.run(0.3)
            rig.arm.release()
            rig.run(6.0)
            lies = rig.arm.q.copy()
            old.append(np.rad2deg(np.abs(rig.driver.joints.position - lies).max()))
            rows: list[tuple[float, float]] = []
            rig.on_step = lambda r=rig, k=rows, a=lies: k.append((np.abs(r.arm.q - a).max(), np.abs(r.arm.v).max()))
            rig.driver.enable(i_understand_the_risk=True, recover=True)
            ready += rig.run(6.0, lambda r=rig: r.driver.ready)
            way, fast = np.rad2deg(np.array(rows).max(axis=0))
            moved.append(way)
            speed.append(fast)
    return {
        "runs": 12,
        "ready": ready,
        "old_pose_wrong_by_deg_max": round(float(max(old)), 1),
        "arm_moves_deg_max": round(float(max(moved)), 2),
        "speed_deg_s_max": round(float(max(speed)), 1),
    }


def gripper() -> dict:
    """The switch is released while the gripper closes."""
    with Rig(FAST, q=AIR) as rig:
        rig.start()
        rig.driver.grip(1.0)
        rig.run(3.0)
        rig.driver.grip(0.0)
        rig.run(0.5)
        rig.pressing = False
        t, jaw, last = rig.now, rig.arm.gripper, None
        while last != rig.arm.gripper:
            last = rig.arm.gripper
            rig.step()
        return {"stops_after_ms": round((rig.now - t) * 1000), "way_rad": round(rig.arm.gripper - jaw, 2)}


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


def drift() -> dict:
    """The angle of J2 runs away while the arm stands still and nobody holds the switch."""
    rates = (-2.0, -0.5, 0.1, 0.3, 0.5, 1.0, 2.0)
    moved = []
    for speed in (0.2, 0.5):
        for rate in rates:
            with Rig(SafetyConfig(max_speed=speed), q=AIR) as rig:
                rig.start()
                rig.pressing = False
                rig.run(0.3)
                there, begin, right = rig.arm.q.copy(), rig.now, rig.arm._feedback

                def wrong(rig=rig, rate=rate, begin=begin, right=right):
                    q = rig.arm.q
                    rig.arm.q = q + np.array([0.0, rate * (rig.now - begin), 0.0, 0.0, 0.0, 0.0])
                    frame = right()
                    rig.arm.q = q
                    return frame

                rig.arm._feedback = wrong
                rig.on_step = lambda rig=rig, there=there: moved.append(np.abs(rig.arm.q - there).max())
                rig.run(3.0)
                assert rig.driver.state is State.FAULT
    return {"runs": 2 * len(rates), "largest_way_deg": round(float(np.rad2deg(max(moved))), 1)}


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
        ("gripper_switch", gripper),
        ("wrong_angle_frame", wrong_frames),
        ("waking_a_fallen_arm", waking),
        ("stuck_joint", stuck),
        ("drifting_angle", drift),
        ("lost_frames", loss),
        ("driver_step", step_time),
    ):
        results[name] = job()
        print(name, json.dumps(results[name]), flush=True)
    (ROOT / "results.json").write_text(json.dumps(results, indent=1) + "\n", encoding="utf-8", newline="\n")


if __name__ == "__main__":
    main()
