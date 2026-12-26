import json
import zipfile

import can
import numpy as np
import pytest

from a1x import protocol as p
from a1x.log import Recorder, from_line, read, replay, to_line
from a1x.report import pack, summary
from a1x.sim import Rig
from a1x.state import State
from a1x.transport import Frame

AIR = np.deg2rad([0.0, 40.0, -60.0, 20.0, 0.0, 0.0])


@pytest.fixture
def folder(tmp_path):
    recorder = Recorder(tmp_path / "s", 1_700_000_000.0)
    with Rig(q=AIR, record=recorder.frame) as rig:
        rig.start()
        rig.go(AIR + [0.1, 0, 0, 0, 0, 0])
    recorder.event(1.0, "a note")
    recorder.close()
    return tmp_path / "s"


def test_line():
    frame = Frame(0x053, b"\x05", fd=False)
    assert to_line(1.5, "T", frame) == "(1.500000) a1x 053#05 T"
    assert from_line("(1.500000) a1x 053#05 T") == (1.5, "T", frame)
    assert from_line("(2.0) can0 052##1AABB") == (2.0, "R", Frame(0x052, b"\xaa\xbb"))
    with pytest.raises(ValueError):
        from_line("hello")


def test_python_can_reads_the_same_frames(folder):
    mine = list(read(folder / "bus.log"))
    theirs = list(can.CanutilsLogReader(folder / "bus.log"))
    assert len(mine) == len(theirs) > 500
    for (t, way, frame), m in zip(mine, theirs, strict=True):
        assert (frame.id, frame.data, frame.fd, way == "R") == (m.arbitration_id, bytes(m.data), m.is_fd, m.is_rx)
        assert t == pytest.approx(m.timestamp)


def test_replay_shows_the_angles_again(folder):
    angles = []
    for _, driver in replay(folder / "bus.log"):
        assert driver.sent == 0
        if driver.state is State.MONITORING:
            angles.append(driver.joints.position)
    assert np.allclose(angles[0], AIR, atol=2e-3)
    assert np.allclose(angles[-1], AIR + [0.1, 0, 0, 0, 0, 0], atol=5e-3)


def test_report(folder):
    target = pack(folder, "J1 went to the left")
    with zipfile.ZipFile(target) as z:
        assert set(z.namelist()) == {"summary.json", "notes.txt", "bus.log", "events.txt"}
        info = json.loads(z.read("summary.json"))
        assert z.read("notes.txt") == b"J1 went to the left"
    assert info["joints"]["J1"]["last_deg"] == pytest.approx(5.73, abs=0.2)
    assert info["frames"]["R 0x052"]["mean_gap_ms"] == pytest.approx(5.0, abs=0.01)
    assert info["unreadable"] == 0
    assert "node" not in json.dumps(info)


def test_summary_counts_broken_frames(tmp_path):
    f = tmp_path / "bus.log"
    f.write_text(to_line(0.0, "R", Frame(p.FrameId.FEEDBACK, bytes(32))) + "\n")
    assert summary(f)["unreadable"] == 1


def test_report_without_a_recording(tmp_path):
    with pytest.raises(FileNotFoundError):
        pack(tmp_path)
