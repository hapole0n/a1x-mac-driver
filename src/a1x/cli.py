"""Command line: a1x scan, monitor, sim, move, pose, replay, report."""

from __future__ import annotations

import argparse
import csv
import re
import shutil
import sys
import time
from collections import Counter
from collections.abc import Callable
from contextlib import nullcontext
from pathlib import Path
from typing import TYPE_CHECKING

import can
import numpy as np

import a1x
from a1x import protocol as p
from a1x.driver import Driver
from a1x.kinematics import Kinematics
from a1x.limits import HARD_SPEED_CAP, GateError, SafetyConfig
from a1x.log import replay
from a1x.report import pack
from a1x.session import Session
from a1x.state import State, StateError
from a1x.transport import HELP, TransportError, open_transport

if TYPE_CHECKING:
    from a1x.keys import SpaceBar

PATIENCE = 60.0  # s in which `a1x move` waits for the space bar, then it ends

RISK = """This moves a real arm. It has no brakes, it falls when the power goes, and this driver has so far been tested
only on the simulated arm. Read docs/FIRST_RUN.md, keep a hand on the power switch and add --i-understand-the-risk."""
NAMES = {
    p.FrameId.FEEDBACK: "angles",
    p.FrameId.STATUS: "status",
    p.FrameId.VERSION: "version",
    p.FrameId.HEARTBEAT: "THE PROGRAM OF THE VENDOR IS RUNNING",
    p.FrameId.JOINT_COMMAND: "COMMAND FROM ANOTHER PROGRAM",
    p.FrameId.GRIPPER_COMMAND: "COMMAND FROM ANOTHER PROGRAM",
    p.FrameId.FUNCTION: "COMMAND FROM ANOTHER PROGRAM",
}


def table(driver: Driver) -> str:
    """Angles, efforts and status of the joints as a small table."""
    j, model = driver.joints, driver.kinematics.model
    words = [p.describe_status(w) for w in driver.status] if driver.status else ["not reported yet"] * 7
    head = f"{driver.state.value:<12} {driver.received} frames received, {driver.sent} sent"
    rows = [head, " joint    angle    effort   limits            status"]
    for i in range(6):
        low, high = np.rad2deg([model.joints[i].lower, model.joints[i].upper])
        rows.append(
            f" J{i + 1}   {np.rad2deg(j.position[i]):8.2f}  {j.effort[i]:8.2f}   {low:6.0f} to {high:4.0f}   "
            f" {words[i]}"
        )
    rows.append(f" grip {np.rad2deg(j.gripper):8.2f}  {j.gripper_effort:8.2f}{'':21}{words[6]}")
    if not np.any(np.isnan(j.position)):
        x, y, z = driver.kinematics.fk(j.position)[:3, 3] * 1000
        rows.append(f" fingertips x {x:.0f}  y {y:.0f}  z {z:.0f} mm")
    return "\n".join(
        rows + [f" note: {w}" for w in driver.warnings] + ([f" STOP: {driver.fault}"] if driver.fault else [])
    )


def cmd_scan(args: argparse.Namespace) -> int:
    """Lists adapters, or listens on one bus and counts frames. Sends nothing."""
    if not args.bus:
        found = can.detect_available_configs(interfaces=["pcan", "socketcan"] if shutil.which("ip") else ["pcan"])
        for c in found:
            print(f"{c['interface']}:{c['channel']}")
        print("no adapter found" if not found else "listen with: a1x scan --bus NAME")
        print(HELP)
        return 0
    if args.bus == "sim":
        with Session("sim") as s:
            counts: Counter[int] = Counter()
            s.driver.record = lambda _t, _way, f: counts.update([f.id])
            time.sleep(args.seconds)
    else:
        counts = Counter()
        bus = open_transport(args.bus)
        end = time.monotonic() + args.seconds
        while time.monotonic() < end:
            frame = bus.receive()
            if frame:
                counts[frame.id] += 1
            else:
                time.sleep(0.001)
        bus.close()
    for i, n in sorted(counts.items()):
        print(f"0x{i:03x}  {n:6d} frames  {n / args.seconds:7.1f} per second  {NAMES.get(i, 'unknown')}")
    if not counts:
        print("silence: is the arm on, is the cable in, is the bus terminated, does the adapter know CAN FD")
    return 0 if p.FrameId.FEEDBACK in counts else 1


def cmd_monitor(args: argparse.Namespace) -> int:
    """Shows the angles. Sends nothing."""
    with Session(args.bus, folder=folder(args)) as s:
        s.listen(5.0)
        end = time.monotonic() + args.seconds if args.seconds else np.inf
        lines = 0
        try:
            while time.monotonic() < end and s.driver.state is not State.FAULT:
                text = table(s.driver)
                if sys.stdout.isatty() and lines:
                    print(f"\x1b[{lines}A\x1b[J", end="")
                print(text, flush=True)
                lines = text.count("\n") + 1
                time.sleep(0.1 if sys.stdout.isatty() else 1.0)
        except KeyboardInterrupt:
            pass
    saved(args, s)
    return 0


def goals(words: list[str], now: np.ndarray) -> np.ndarray:
    """J1=10 sets a joint in degrees, J1+=5 and J1-=5 move it from where it is. The other joints stay."""
    goal = now.copy()
    for word in words:
        m = re.fullmatch(r"[jJ]([1-6])(=|\+=|-=)(-?\d+(?:\.\d+)?)", word)
        if not m:
            raise ValueError(f"cannot read '{word}', write J1=10 or J1+=5")
        i, value = int(m[1]) - 1, float(m[3])
        goal[i] = value if m[2] == "=" else goal[i] + (value if m[2] == "+=" else -value)
    return goal


def cmd_move(args: argparse.Namespace) -> int:
    """Moves joints while the space bar is held."""
    if not args.i_understand_the_risk and args.bus != "sim":
        print(RISK)
        return 2
    if args.auto and args.bus != "sim":
        print("--auto works only with the simulated arm")
        return 2
    from a1x.keys import SpaceBar, soft_end

    config = SafetyConfig(max_speed=args.speed)
    with soft_end(), nullcontext() if args.auto else SpaceBar() as bar:
        session = Session(args.bus, config, folder(args))
        try:
            with session as s:
                ok = perform(args, s, bar)
        finally:
            saved(args, session)
    return 0 if ok else 1


def perform(args: argparse.Namespace, s: Session, bar: SpaceBar | None) -> bool:
    """The move and the gripper of `a1x move`. True if everything was done."""
    now = s.listen(5.0)
    goal = goals(args.goal, now)
    print(table(s.driver))
    print("goal  ", "  ".join(f"J{i + 1} {a:.1f}" for i, a in enumerate(goal)))
    s.enable(i_understand_the_risk=True, recover=args.recover, cancel=bar.ended if bar else None)
    print("ready")
    hold = bar.held if bar else lambda: True

    def over() -> bool:
        return s.driver.state is not State.ENABLED or (bar is not None and bar.ended())

    def announce(what: str) -> bool:
        """Says what comes next. Only a press after this line starts it: the space bar has to be up before."""
        if bar is None:
            print(what)
            return True
        if not s.wait(lambda: over() or bar.free(), 1.0):
            print("let go of the space bar first")
            s.wait(lambda: over() or bar.free(), PATIENCE)
        if over() or not bar.free():
            return False
        print(f"{what}: hold the space bar to move, let go to stop, any other key ends")
        return True

    def again(action: Callable[[], bool]) -> bool:
        """Until it is done: after the space bar was released the action waits for it and goes on."""
        while True:
            try:
                if action():
                    return True
            except GateError as e:
                print(f"refused: {e}")
                return False
            if bar is None or not s.wait(lambda: over() or bar.held(), PATIENCE) or over():
                return False

    if np.allclose(goal, now):  # J1+=0: only hold the pose, to see whether the arm takes setpoints
        print("holding this pose for 10 s" + (", any key except the space bar ends" if bar else ""))
        s.wait(over, 10.0)
        ok = s.driver.state is State.ENABLED
    else:
        ok = announce("the arm moves") and again(lambda: s.move(goal, hold, args.speed))
    if ok and args.grip is not None:
        ok = announce("the gripper moves") and again(lambda: s.grip(args.grip, hold))
    s.wait(lambda: False, 0.3)
    print(table(s.driver))
    return ok


def cmd_sim(args: argparse.Namespace) -> int:
    """Pick and place with the simulated arm, as fast as the computer can."""
    from a1x.sim.demo import pick_and_place

    result = pick_and_place(pull_at=args.pull_cable)
    for t, text in result.events:
        print(f"{t:7.2f} s  {text}")
    print(f"largest distance between target and arm: {result.largest_lag_deg:.2f} deg")
    return 0 if result.finished or args.pull_cable is not None else 1


def cmd_pose(args: argparse.Namespace) -> int:
    """Where the fingertips are for six angles. For comparing with a ruler."""
    kin = Kinematics()
    q = np.deg2rad(args.degrees)
    for name, point in zip(["base", *(f"J{i}" for i in range(1, 7)), "fingertips"], kin.points(q), strict=True):
        print(f"{name:<11} x {point[0] * 1000:7.1f}   y {point[1] * 1000:7.1f}   z {point[2] * 1000:7.1f} mm")
    return 0


def cmd_replay(args: argparse.Namespace) -> int:
    """Reads a recording through the same driver and shows or exports the angles."""
    last, driver = -1.0, None
    out = csv.writer(sys.stdout, lineterminator="\n") if args.csv else None
    if out:
        out.writerow(["time", *(f"J{i}_deg" for i in range(1, 7)), "gripper_deg"])
    for t, driver in replay(args.log):
        if t - last < args.every or driver.state is not State.MONITORING:
            continue
        last = t
        q = [*np.rad2deg(driver.joints.position), np.rad2deg(driver.joints.gripper)]
        if out:
            out.writerow([f"{t:.3f}", *(f"{a:.3f}" for a in q)])
        else:
            print(f"{t:8.2f} s  " + "  ".join(f"{a:7.2f}" for a in q))
    if driver is None:
        print("the file is empty", file=sys.stderr)
        return 1
    if not out:
        print(table(driver))
    return 0


def cmd_report(args: argparse.Namespace) -> int:
    """Packs a session into one file."""
    target = pack(args.folder, args.notes)
    print(f"{target}  {target.stat().st_size / 1024:.0f} KB")
    return 0


def folder(args: argparse.Namespace) -> Path | None:
    """Folder of the recording. A real arm is always recorded."""
    if args.log is None and args.bus != "sim":
        args.log = Path("sessions") / time.strftime("%Y-%m-%d_%H%M%S")
    return args.log


def saved(args: argparse.Namespace, session: Session) -> None:
    """Says where the recording is."""
    if session.recorder:
        print(f"recorded in {args.log}, pack it with: a1x report {args.log}")


def parser() -> argparse.ArgumentParser:
    """All commands."""
    top = argparse.ArgumentParser(prog="a1x", description="Galaxea A1X without ROS. Only `move` sends anything.")
    top.add_argument("--version", action="version", version=a1x.__version__)
    sub = top.add_subparsers(dest="command", required=True)

    def add(name: str, run: object) -> argparse.ArgumentParser:
        s = sub.add_parser(name, help=(run.__doc__ or "").splitlines()[0])
        s.set_defaults(run=run)
        return s

    def bus(s: argparse.ArgumentParser) -> None:
        s.add_argument("--bus", default="sim", help="sim, pcan:PCAN_USBBUS1, slcan:/dev/tty.usbmodem1, socketcan:can0")
        s.add_argument("--log", type=Path, help="folder for the recording")

    s = add("scan", cmd_scan)
    s.add_argument("--bus")
    s.add_argument("--seconds", type=float, default=2.0)
    s = add("monitor", cmd_monitor)
    bus(s)
    s.add_argument("--seconds", type=float)
    s = add("sim", cmd_sim)
    s.add_argument("--pull-cable", type=float, metavar="SECONDS", help="pulls the cable at this time")
    s = add("move", cmd_move)
    bus(s)
    s.add_argument("goal", nargs="+", help="J1=10 or J1+=5, in degrees")
    s.add_argument("--speed", type=float, default=0.1, help=f"rad/s, 0.1 is 6 deg/s, at most {HARD_SPEED_CAP}")
    s.add_argument("--grip", type=float, help="at the end, with the space bar held: 0 closes the gripper, 1 opens it")
    s.add_argument("--recover", action="store_true", help="wake a released arm, the motors let go for a moment")
    s.add_argument("--auto", action="store_true", help="no space bar, only with the simulated arm")
    s.add_argument("--i-understand-the-risk", action="store_true")
    s = add("pose", cmd_pose)
    s.add_argument("degrees", nargs=6, type=float)
    s = add("replay", cmd_replay)
    s.add_argument("log", type=Path)
    s.add_argument("--every", type=float, default=0.5, help="seconds between two lines")
    s.add_argument("--csv", action="store_true")
    s = add("report", cmd_report)
    s.add_argument("folder", type=Path)
    s.add_argument("--notes", default="", help="what you saw")
    return top


def main(argv: list[str] | None = None) -> int:
    """Entry point of `a1x`."""
    args = parser().parse_args(argv)
    try:
        return args.run(args)
    except KeyboardInterrupt:
        print("a1x: ended from outside", file=sys.stderr)
        return 130
    except (StateError, TransportError, GateError, ValueError, RuntimeError, OSError) as e:
        print(f"a1x: {e}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
