from dataclasses import fields

import numpy as np
import pytest

from a1x import protocol as p
from a1x.limits import HARD_SPEED_CAP, Gate, GateError, SafetyConfig

START = np.deg2rad([0.0, 40.0, -60.0, 20.0, 0.0, 0.0])
J, G, F = p.FrameId.JOINT_COMMAND, p.FrameId.GRIPPER_COMMAND, p.FrameId.FUNCTION


@pytest.fixture
def gate():
    g = Gate(SafetyConfig())
    g.open(START)
    return g


def test_the_present_pose_passes(gate):
    gate.check(J, p.encode_joints(START), START)


def test_nothing_passes_before_and_after_a_session():
    g = Gate(SafetyConfig())
    with pytest.raises(GateError, match="no session"):
        g.check(J, p.encode_joints(START), START)
    g.open(START)
    g.close()
    with pytest.raises(GateError, match="no session"):
        g.check(J, p.encode_joints(START), START)


def test_a_jump_is_refused(gate):
    with pytest.raises(GateError, match="jump"):
        gate.check(J, p.encode_joints(START + [0.01, 0, 0, 0, 0, 0]), START)


def test_running_away_from_the_arm_is_refused_and_coming_back_is_not(gate):
    q = START.copy()
    with pytest.raises(GateError, match="away from its target"):
        for _ in range(1000):
            q[0] += 0.001
            gate.check(J, p.encode_joints(q), START)
    assert q[0] == pytest.approx(SafetyConfig().gate_lead, abs=0.002)
    gate.check(J, p.encode_joints(gate.last - [0.001, 0, 0, 0, 0, 0]), START)


@pytest.mark.parametrize("joint", range(6))
@pytest.mark.parametrize("side", [-1, 1])
def test_every_joint_limit(gate, joint, side):
    model, margin = gate.kinematics.model, SafetyConfig().joint_margin
    q = START.copy()
    q[joint] = (model.lower + margin)[joint] - 0.01 if side < 0 else (model.upper - margin)[joint] + 0.01
    with pytest.raises(GateError, match=f"J{joint + 1}"):
        gate.check_pose(q)


def test_the_table(gate):
    with pytest.raises(GateError, match="above the table"):
        gate.check_pose(np.deg2rad([0.0, 100.0, 0.0, 0.0, 0.0, 0.0] - np.array([0, 0, 5, 0, 0, 0])))


def test_an_arm_at_rest_outside_the_margin_may_only_go_inside():
    rest = np.array([0.0, 0.0, 0.026, 0.0, 0.0, 0.0])  # the elbow reads +1.5 deg at rest
    g = Gate(SafetyConfig())
    g.open(rest)
    g.check_pose(rest)
    g.check_pose(rest + [0, 0.1, -0.1, 0, 0, 0])
    with pytest.raises(GateError):
        g.check_pose(rest + [0, 0, 0.01, 0, 0, 0])
    with pytest.raises(GateError, match="outside its joint limits"):
        Gate(SafetyConfig()).open(rest + [0, 0, 0.1, 0, 0, 0])


def test_function_frames(gate):
    with pytest.raises(GateError, match="running stream"):
        gate.check(F, b"\x01", START)
    gate.check(J, p.encode_joints(START), START)
    gate.check(F, b"\x01", START)
    for code in (0, 2, 3, 4):
        with pytest.raises(GateError, match="not allowed"):
            gate.check(F, bytes([code]), START)


def test_gripper(gate):
    gate.check(G, p.encode_gripper(-0.5), START)
    with pytest.raises(GateError, match="jumps"):
        gate.check(G, p.encode_gripper(-0.6), START)
    with pytest.raises(GateError, match="outside"):
        gate.check(G, p.encode_gripper(0.6), START)


@pytest.mark.parametrize("frame_id", [0x023, 0x052, 0x7FF])
def test_unknown_frames(gate, frame_id):
    with pytest.raises(GateError, match="not a command"):
        gate.check(frame_id, bytes(8), START)


def test_speed_and_torque_fields_stay_empty(gate):
    data = bytearray(p.encode_joints(START))
    for at in (2, 8):
        broken = data.copy()
        broken[at + 1] = 1
        with pytest.raises(GateError, match="must be 0"):
            gate.check(J, bytes(broken), START)
    data[4:6] = (0).to_bytes(2, "big")
    with pytest.raises(GateError, match="gains"):
        gate.check(J, bytes(data), START)


def test_random_bytes_never_pass(gate):
    rng = np.random.default_rng(3)
    for size in (0, 1, 10, 12, 48, 59, 60, 64):
        for _ in range(300):
            with pytest.raises(GateError):
                gate.check(J, rng.bytes(size), START)


def test_random_targets_that_pass_keep_every_limit():
    rng = np.random.default_rng(4)
    config = SafetyConfig()
    g = Gate(config)
    g.open(START)
    model, passed, last = g.kinematics.model, 0, START
    for _ in range(4000):
        q = last + rng.normal(0.0, 0.0012, 6) + rng.choice([0, 0.0008], 6) * rng.choice([-1, 1])
        try:
            g.check(J, p.encode_joints(q), last)
        except GateError:
            continue
        passed += 1
        assert np.abs(g.last - last).max() <= 1.25 * config.max_speed * 0.005 + 1e-3
        assert np.all(g.last > model.lower + config.joint_margin - 1e-3)
        assert np.all(g.last < model.upper - config.joint_margin + 1e-3)
        assert g.height(g.last) > config.min_height - 2e-3
        last = g.last
    assert passed > 100 and g.refused > 100


@pytest.mark.parametrize(
    "bad",
    [
        {"max_speed": HARD_SPEED_CAP + 0.01},
        {"max_speed": 0.0},
        {"joint_margin": -0.1},
        {"ramp_time": 0.0},
        {"stuck_time": 0.5},
        {"gate_lead": 100.0},
        {"min_height": -5.0},
        {"max_effort": 1e9},
        {"feedback_timeout": 1e9},
        {"gripper_open": 0.0, "gripper_closed": -0.5},
        {"max_lead": 0.15, "stuck_time": 0.2},
    ],
)
def test_configuration_is_checked(bad):
    with pytest.raises(ValueError):
        SafetyConfig(**bad)


@pytest.mark.parametrize("name", [f.name for f in fields(SafetyConfig)])
def test_no_field_can_be_switched_off(name):
    """Every field has a largest value, also one that is added later."""
    for value in (np.nan, np.inf, -np.inf, 1e6, -1e6):
        with pytest.raises(ValueError, match=name):
            SafetyConfig(**{name: value})
