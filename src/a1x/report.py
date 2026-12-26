"""`a1x report`: one zip file with everything that is needed to understand a session on the arm."""

from __future__ import annotations

import json
import platform
import zipfile
from collections import defaultdict
from pathlib import Path

import can
import numpy as np

import a1x
from a1x import protocol as p
from a1x.log import read


def summary(path: Path) -> dict:
    """Numbers of a recording: how many frames, how regular, how far and how hard every joint went."""
    times: dict[str, list[float]] = defaultdict(list)
    angles, efforts, words, unreadable = [], [], set(), 0
    first = last = None
    for t, way, frame in read(path):
        first, last = t if first is None else first, t
        times[f"{way} 0x{frame.id:03x}"].append(t)
        try:
            if frame.id == p.FrameId.FEEDBACK:
                fb = p.decode_feedback(frame.data)
                angles.append(fb.position)
                efforts.append(np.abs(fb.effort))
            elif frame.id == p.FrameId.STATUS:
                words.add(p.decode_status(frame.data))
        except p.ProtocolError:
            unreadable += 1
    out: dict = {"seconds": round((last or 0.0) - (first or 0.0), 3), "unreadable": unreadable, "frames": {}}
    for key, ts in sorted(times.items()):
        gaps = np.diff(ts) * 1000.0
        row: dict = {"count": len(ts)}
        if len(gaps):
            row |= {"mean_gap_ms": round(float(gaps.mean()), 3), "longest_gap_ms": round(float(gaps.max()), 3)}
        out["frames"][key] = row
    if angles:
        a, e = np.rad2deg(np.array(angles)), np.array(efforts)
        out["joints"] = {
            name: {
                "first_deg": round(float(a[0, i]), 2),
                "last_deg": round(float(a[-1, i]), 2),
                "min_deg": round(float(a[:, i].min()), 2),
                "max_deg": round(float(a[:, i].max()), 2),
                "max_effort": round(float(e[:, i].max()), 2),
            }
            for i, name in enumerate([*(f"J{k}" for k in range(1, 7)), "gripper"])
        }
    out["status_words"] = [[p.describe_status(w) for w in group] for group in sorted(words)]
    return out


def pack(folder: Path, notes: str = "") -> Path:
    """Writes `folder.zip` next to the folder. No name of the computer or of the user goes in."""
    folder = Path(folder)
    if not (folder / "bus.log").exists():
        raise FileNotFoundError(f"{folder} has no bus.log")
    info = summary(folder / "bus.log")
    info["software"] = {
        "a1x-mac-driver": a1x.__version__,
        "python": platform.python_version(),
        "python-can": can.__version__,
        "system": f"{platform.system()} {platform.release()} {platform.machine()}",
    }
    target = folder.with_name(folder.name + ".zip")
    with zipfile.ZipFile(target, "w", zipfile.ZIP_DEFLATED) as z:
        z.writestr("summary.json", json.dumps(info, indent=1))
        z.writestr("notes.txt", notes)
        for name in ("bus.log", "events.txt"):
            if (folder / name).exists():
                z.write(folder / name, name)
    return target
