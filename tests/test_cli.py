import numpy as np
import pytest

from a1x.cli import goals, main
from a1x.session import Session
from a1x.sim.demo import CUBE, TO, pick_and_place
from a1x.state import State, StateError


def test_goals():
    now = np.array([1.0, 2.0, 3.0, 4.0, 5.0, 6.0])
    assert goals(["J1=10", "j2+=5", "J6-=1.5", "J3=-30"], now).tolist() == [10.0, 7.0, -30.0, 4.0, 5.0, 4.5]
    for word in ("J7=1", "J1", "J1=x", "1=1"):
        with pytest.raises(ValueError):
            goals([word], now)


def test_move_on_a_real_bus_needs_the_flag(capsys):
    assert main(["move", "J1=10", "--bus", "pcan:PCAN_USBBUS1"]) == 2
    assert "falls when the power goes" in capsys.readouterr().out


def test_automatic_moves_only_in_the_simulation(capsys):
    assert main(["move", "J1=10", "--bus", "pcan:PCAN_USBBUS1", "--auto", "--i-understand-the-risk"]) == 2
    assert "only with the simulated arm" in capsys.readouterr().out


def test_monitor_and_scan(capsys):
    assert main(["scan", "--bus", "sim", "--seconds", "0.5"]) == 0
    assert "0x052" in capsys.readouterr().out
    assert main(["monitor", "--seconds", "0.3"]) == 0
    assert "0 sent" in capsys.readouterr().out


def test_move_record_report_replay(tmp_path, capsys):
    folder = tmp_path / "session"
    assert main(["move", "J1=5", "J2=30", "--auto", "--speed", "0.5", "--log", str(folder)]) == 0
    assert main(["report", str(folder)]) == 0
    assert folder.with_name("session.zip").exists()
    capsys.readouterr()
    assert main(["replay", str(folder / "bus.log"), "--csv", "--every", "0.1"]) == 0
    rows = capsys.readouterr().out.splitlines()
    assert rows[0].startswith("time,J1_deg")
    assert float(rows[-1].split(",")[1]) == pytest.approx(5.0, abs=0.3)


def test_the_gripper_needs_a_press_of_its_own(monkeypatch, capsys):
    """The bar is still held when the move is done. It has to go up before the gripper is announced."""

    class Bar:
        quit = down = False

        def __enter__(self):
            return self

        def __exit__(self, *_):
            pass

        def heard(self):
            said.append(capsys.readouterr().out)
            return "".join(said)

        def held(self):
            if "the gripper moves" in self.heard():
                self.quit = True
                return False
            self.down = True
            return True

        def free(self):
            if self.down and "let go of the space bar first" in self.heard():
                self.down = False
            return not self.down

        def ended(self):
            return self.quit

    said = []
    monkeypatch.setattr("a1x.keys.SpaceBar", Bar)
    assert main(["move", "J1=2", "--speed", "0.5", "--grip", "0"]) == 1
    text = "".join(said) + capsys.readouterr().out
    assert text.index("the arm moves") < text.index("let go of the space bar first") < text.index("the gripper moves")
    before, after = (float(line.split()[1]) for line in text.splitlines() if line.startswith(" grip"))
    assert after == pytest.approx(before, abs=0.1)  # the noise is a few hundredths


def test_a_bar_that_hangs_for_ever_ends_without_a_move(monkeypatch, capsys):
    class Bar:
        def __enter__(self):
            return self

        def __exit__(self, *_):
            pass

        def held(self):
            return True

        def free(self):
            return False

        def ended(self):
            return False

    monkeypatch.setattr("a1x.keys.SpaceBar", Bar)
    monkeypatch.setattr("a1x.cli.PATIENCE", 0.5)
    assert main(["move", "J1=20", "--speed", "0.5"]) == 1
    text = capsys.readouterr().out
    assert "let go of the space bar first" in text and "hold the space bar to move" not in text
    angles = [float(line.split()[1]) for line in text.splitlines() if line.startswith(" J1 ")]
    assert angles[-1] == pytest.approx(angles[0], abs=0.1)


def test_the_gripper_closes(capsys):
    assert main(["move", "J1=2", "--speed", "0.5", "--grip", "0", "--auto"]) == 0
    last = [line for line in capsys.readouterr().out.splitlines() if line.startswith(" grip")][-1]
    assert abs(float(last.split()[1])) < 4.0


def test_errors_are_one_line(capsys):
    assert main(["scan", "--bus", "gs_usb:0"]) == 1
    assert capsys.readouterr().err.startswith("a1x: gs_usb cannot be used")


def test_pose(capsys):
    assert main(["pose", "0", "0", "0", "0", "0", "0"]) == 0
    assert "137.2" in capsys.readouterr().out


def test_session_in_real_time():
    with Session("sim") as s:
        assert s.listen()[2] == pytest.approx(1.49, abs=0.2)
        with pytest.raises(StateError):
            s.enable()
        s.enable(i_understand_the_risk=True)
        assert s.move([5, 20, -20, 0, 0, 0], hold=lambda: True)
        assert not s.move([25, 20, -20, 0, 0, 0], hold=lambda: s.driver.joints.position[0] < 0.12)
        assert 0.1 < s.driver.joints.position[0] < 0.25  # 0.12 and the way of the soft stop
    assert s.driver.state is State.DISCONNECTED


def test_pick_and_place():
    demo = pick_and_place(after=0.0)
    assert demo.finished
    assert np.allclose(demo.cube[:2], TO, atol=0.003)
    assert demo.cube[2] == CUBE / 2
    assert demo.largest_lag_deg < 2.5


def test_pick_and_place_with_a_pulled_cable():
    demo = pick_and_place(pull_at=5.0, after=0.2)
    assert not demo.finished
    texts = [text for _, text in demo.events]
    assert "the cable is pulled" in texts and any("no angles" in t for t in texts)
