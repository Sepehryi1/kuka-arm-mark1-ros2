import numpy as np
import pytest

from kuka_arm_gui_repaired.kinematics.solver import (
    MODE_AXIS, MODE_FULL, MODE_POSITION, angle_between, quaternion_to_matrix, rpy_to_matrix)
from kuka_arm_gui_repaired.validation import joint_target_error, trajectory_error

Q = {"j1": 0.4, "j2": -0.6, "j3": -1.2, "j4": 0.5, "j5": 0.3}
ZERO = {n: 0.0 for n in Q}


def test_quaternion_roundtrip(kin):
    pose = kin.pose_dict(Q)
    assert np.allclose(quaternion_to_matrix(pose["quaternion"]), pose["matrix"][:3, :3])
    assert np.allclose(rpy_to_matrix(*np.radians(pose["rpy"])), pose["matrix"][:3, :3])


@pytest.mark.parametrize("mode", [MODE_FULL, MODE_AXIS, MODE_POSITION])
def test_reachable_target_converges(kin, mode):
    pose = kin.pose_dict(Q)
    result = kin.solve_ik(pose["position"], pose["rpy"], ZERO, mode=mode)
    assert result.success
    got = kin.pose_dict(result.joints)
    assert np.linalg.norm(got["position"] - pose["position"]) <= 0.002
    if mode == MODE_AXIS:
        assert angle_between(got["matrix"][:3, 2], pose["matrix"][:3, 2]) <= 0.015
    assert joint_target_error(result.joints, kin.limits) is None


def test_full_mode_does_not_silently_relax(kin):
    pose = kin.pose_dict(Q)
    rpy = pose["rpy"] + np.array([0.0, 0.0, 25.0])
    assert not kin.solve_ik(pose["position"], rpy, Q, mode=MODE_FULL).success
    assert kin.solve_ik(pose["position"], rpy, Q, mode=MODE_POSITION).success


def test_unreachable_and_nonfinite_rejected(kin):
    assert not kin.solve_ik([5, 5, 5], [0, 0, 0], ZERO, mode=MODE_POSITION).success
    with pytest.raises(ValueError):
        kin.solve_ik([np.nan, 0, 0], [0, 0, 0], ZERO)


def test_old_ik_request_pose_is_not_exactly_reachable(kin):
    """Old request: the typed position + the orientation of an approximate solution."""
    pose = kin.pose_dict(Q)
    typed = np.round(pose["position"], 3)
    old = kin.solve_ik(typed, np.round(pose["rpy"], 3), Q)
    assert old.success
    asked_rpy = kin.pose_dict(old.joints)["rpy"]
    kin.position_tolerance = kin.orientation_tolerance = 1e-5  # MoveIt KDL default epsilon
    assert not kin.solve_ik(typed, asked_rpy, old.joints).success
    exact = kin.pose_dict(old.joints)
    assert kin.solve_ik(exact["position"], exact["rpy"], old.joints).success


def test_trajectory_validation(kin):
    goal = dict(ZERO, j1=0.2)
    names = list(Q)
    good = [[0.0] * 5, [0.2, 0, 0, 0, 0]]
    assert trajectory_error(names, good, goal, ZERO, kin.limits) is None
    assert "end" in trajectory_error(names, good[:1], goal, ZERO, kin.limits)
    assert "start" in trajectory_error(names, good[1:], goal, ZERO, kin.limits)
    assert trajectory_error(names, [], goal, ZERO, kin.limits)
    assert "outside" in joint_target_error(dict(ZERO, j2=1.5), kin.limits)
