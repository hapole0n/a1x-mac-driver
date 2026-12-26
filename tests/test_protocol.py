import numpy as np
import pytest
from hypothesis import given
from hypothesis import strategies as st

from a1x import protocol as p

angle = st.floats(-6.5, 6.5, allow_nan=False)


def test_saturation_bytes_of_the_notes():
    # docs/PROTOCOL.md of galaxeo: 6.5 rad is 0x7756, the clamps of the other fields are all 0x7530
    assert p.encode_joints([7.0] * 6)[:2].hex() == "7756"
    top = p.COMMAND_HIGH * p.COMMAND_SCALES
    assert [int(x) for x in top] == [0x7756, 0x7530, 0x7530, 0x7530, 0x7530]


def test_joint_command_worked_out_on_paper():
    # 1 rad = 4700 = 0x125c, -1 rad = 0xeda4, kp 20 * 60 = 1200 = 0x04b0, kd 1 * 150 = 0x0096
    data = p.encode_joints([1.0, -1.0, 0.0, 0.0, 0.0, 0.5])
    assert len(data) == 60
    assert data[:10].hex() == "125c000004b000960000"
    assert data[10:20].hex() == "eda4000004b000960000"
    assert data[50:52].hex() == "092e"


def test_feedback_worked_out_on_paper():
    group = bytes.fromhex("125c02eefda8")  # 1 rad, 1 rad/s, effort -1
    fb = p.decode_feedback(group * 7 + bytes.fromhex("5c2e0024a827"))
    assert np.allclose(fb.position, 1.0)
    assert np.allclose(fb.velocity, 1.0)
    assert np.allclose(fb.effort, -1.0)
    assert fb.footer_ok
    assert not p.decode_feedback(group * 7 + bytes(6)).footer_ok


@given(st.lists(angle, min_size=6, max_size=6))
def test_command_survives_the_way_within_one_count(q):
    fields = p.decode_command(p.encode_joints(q))
    assert np.abs(fields[:, 0] - q).max() <= 1.0 / 4700 + 1e-9
    assert np.all(fields[:, 1] == 0) and np.all(fields[:, 4] == 0)


@given(st.lists(angle, min_size=7, max_size=7), st.lists(st.floats(-40, 40), min_size=7, max_size=7))
def test_feedback_survives_the_way(position, velocity):
    fb = p.decode_feedback(p.encode_feedback(position, velocity, np.zeros(7)))
    assert np.abs(fb.position - position).max() <= 1.0 / 4700 + 1e-9
    assert np.abs(fb.velocity - velocity).max() <= 1.0 / 750 + 1e-9


@pytest.mark.parametrize("bad", [[np.nan] * 6, [np.inf] + [0.0] * 5, [0.0] * 5, [0.0] * 7])
def test_bad_targets_cannot_be_encoded(bad):
    with pytest.raises(p.ProtocolError):
        p.encode_joints(bad)


def test_gain_zero_cannot_be_encoded():
    with pytest.raises(p.ProtocolError):
        p.encode_joints([0.0] * 6, kp=0.0)


@pytest.mark.parametrize("code", [0, 2, 3, 4, 7, 255])
def test_codes_that_drop_the_arm_cannot_be_built(code):
    with pytest.raises(ValueError):
        p.encode_function(code)


@pytest.mark.parametrize("size", [0, 47, 49, 64])
def test_feedback_of_a_wrong_length_is_refused(size):
    with pytest.raises(p.ProtocolError):
        p.decode_feedback(bytes(size))


def test_status_words():
    words = p.decode_status(p.encode_status((0x10, 0, 0, 0, 0, 2, 0x1010)))
    assert words == (0x10, 0, 0, 0, 0, 2, 0x1010)
    assert [p.describe_status(w) for w in (0, 0x10, 0x1010, 0x20)] == [
        "ok",
        "command timeout",
        "command timeout, gripper fault",
        "unknown 0x0020",
    ]
    with pytest.raises(p.ProtocolError):
        p.decode_status(bytes(14))
