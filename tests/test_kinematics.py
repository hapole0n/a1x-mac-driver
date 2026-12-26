import numpy as np
import pytest

from a1x.dynamics import Dynamics
from a1x.kinematics import Kinematics, rotation, rotation_vector
from a1x.model import a1x

RNG = np.random.default_rng(5)
KIN = Kinematics()
POSES = RNG.uniform(KIN.model.lower, KIN.model.upper, (60, 6))


def test_flange_agrees_with_mujoco(reference):
    flange = Kinematics(tool=(0.0, 0.0, 0.0))
    for row in reference:
        pose = flange.fk(row["q"])
        assert np.allclose(pose[:3, 3], row["position"], atol=1e-8)
        assert np.allclose(pose[:3, :3].ravel(), row["rotation"], atol=1e-8)


def test_gravity_and_mass_matrix_agree_with_mujoco(reference):
    dynamics = Dynamics()
    for row in reference:
        mass, hold = dynamics.terms(np.array(row["q"]))
        assert np.allclose(hold, row["gravity"], atol=1e-7)
        assert np.allclose(mass, row["mass"], atol=1e-7)


def test_payload_adds_its_weight():
    # arm stretched forward: 1 kg at the fingertips pulls on J2 with 9.81 N times the horizontal distance to J2
    q = np.deg2rad([0.0, 150.0, -90.0, -60.0, 0.0, 0.0])
    dynamics = Dynamics()
    more = dynamics.terms(q, 1.0)[1] - dynamics.terms(q)[1]
    assert more[1] == pytest.approx(-9.81 * KIN.points(q)[-1, 0], rel=1e-9)


def test_two_ways_of_forward_kinematics():
    for q in POSES:
        assert np.allclose(KIN.fk(q), KIN.fk_exponentials(q), atol=1e-12)


def test_zero_pose_is_the_sum_of_the_offsets():
    # from the URDF by adding up the origins: x = -0.3 + 0.1747 + 0.08 + 0.022503 + 0.16004
    assert KIN.fk(np.zeros(6))[0, 3] == pytest.approx(0.137243, abs=1e-6)
    assert KIN.fk(np.zeros(6))[2, 3] == pytest.approx(0.08605 + 0.04925 + 0.075485, abs=1e-6)


def test_jacobian_is_the_derivative():
    for q in POSES[:20]:
        jac = KIN.jacobian(q)
        for i in range(6):
            d = np.zeros(6)
            d[i] = 1e-6
            a, b = KIN.fk(q - d), KIN.fk(q + d)
            assert np.allclose(jac[:3, i], (b[:3, 3] - a[:3, 3]) / 2e-6, atol=1e-6)
            assert np.allclose(jac[3:, i], rotation_vector(b[:3, :3] @ a[:3, :3].T) / 2e-6, atol=1e-6)


def test_inverse_kinematics_near_the_present_pose():
    for q in POSES:
        seed = np.clip(q + RNG.uniform(-0.2, 0.2, 6), KIN.model.lower, KIN.model.upper)
        answer = KIN.ik(KIN.fk(q), seed)
        assert answer.ok
        pose = KIN.fk(answer.q)
        assert np.linalg.norm(pose[:3, 3] - KIN.fk(q)[:3, 3]) < 1.1e-4
        assert np.all(answer.q >= KIN.model.lower) and np.all(answer.q <= KIN.model.upper)


def test_inverse_kinematics_says_no_when_the_point_is_too_far():
    pose = np.eye(4)
    pose[:3, 3] = (1.5, 0.0, 0.3)
    answer = KIN.ik(pose, np.zeros(6), restarts=1, iterations=50)
    assert not answer.ok
    assert answer.position_error > 0.5


@pytest.mark.parametrize("angle", [0.0, 1e-9, 1e-3, 1.0, 3.0, np.pi - 1e-7, np.pi])
def test_rotation_vector(angle):
    axis = np.array([0.6, 0.0, 0.8])
    assert np.allclose(rotation_vector(rotation(axis, angle)), axis * angle, atol=1e-6)


def test_limits_come_from_the_urdf():
    assert np.round(np.rad2deg(a1x().lower)).tolist() == [-165, 0, -190, -90, -90, -165]
    assert np.round(np.rad2deg(a1x().upper)).tolist() == [165, 180, 0, 90, 90, 165]
    # everything that moves; with the base (0.786 kg) and the gripper the URDF gives 4.6 kg, the data sheet says 4.2 kg
    assert sum(b.mass for b in a1x().bodies) == pytest.approx(3.83, abs=0.01)
