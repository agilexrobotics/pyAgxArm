"""MDH forward kinematics (offline, no CAN)."""
import math

import pytest

from pyAgxArm import AgxArmFactory, ArmModel, NeroFW, PiperFW, create_agx_arm_config
from pyAgxArm.utiles.mdh_kinematics import fk_from_mdh, get_mdh, jacobian_from_mdh
from pyAgxArm.utiles.tf import rpy_to_rot
from tests.conftest import new_virtual_channel


def _make_arm(robot: str, fw):
    ch = new_virtual_channel("mdh_fk")
    cfg = create_agx_arm_config(
        robot=robot,
        firmeware_version=fw,
        interface="virtual",
        channel=ch,
    )
    return AgxArmFactory.create_arm(cfg)


@pytest.mark.parametrize(
    "robot,fw,n",
    [
        (ArmModel.PIPER, PiperFW.DEFAULT, 6),
        (ArmModel.PIPER_H, PiperFW.DEFAULT, 6),
        (ArmModel.PIPER_L, PiperFW.DEFAULT, 6),
        (ArmModel.PIPER_X, PiperFW.DEFAULT, 6),
        (ArmModel.NERO, NeroFW.DEFAULT, 7),
    ],
)
def test_fk_returns_pose6_list_and_deterministic(robot, fw, n):
    """Driver ``fk`` returns ``[x,y,z,roll,pitch,yaw]`` (m, rad), not MessageAbstract."""
    arm = _make_arm(robot, fw)
    q = [0.0] * n
    a = arm.fk(q)
    b = arm.fk(q)
    assert isinstance(a, list)
    assert len(a) == 6
    assert a == b
    assert all(math.isfinite(x) for x in a)


def test_fk_wrong_length_raises():
    arm = _make_arm(ArmModel.PIPER, PiperFW.DEFAULT)
    with pytest.raises(ValueError):
        arm.fk([0.0] * 5)


def test_get_mdh_fk_from_mdh_piper_zero_configuration():
    """Low-level API: cached table shape matches joint count."""
    mdh = get_mdh("piper")
    assert len(mdh) == 6
    pose = fk_from_mdh(list(mdh), [0.0] * 6)
    assert len(pose) == 6
    assert all(math.isfinite(x) for x in pose)


def test_get_mdh_unknown_robot_raises():
    with pytest.raises(KeyError):
        get_mdh("not_a_robot")


def test_planar_jacobian_includes_link_offsets():
    # The first joint rotates the two-metre offset of the second link.
    mdh = [(0.0, 0.0, 0.0, math.pi / 2), (0.0, 2.0, 0.0, 0.0)]
    jac = jacobian_from_mdh(mdh, [0.0, 0.3])
    assert [row[0] for row in jac] == pytest.approx([-2, 0, 0, 0, 0, 1])
    assert [row[1] for row in jac] == pytest.approx([0, 0, 0, 0, 0, 1])
    with pytest.raises(ValueError, match="joint_radians length"):
        jacobian_from_mdh(mdh, [0.0])


@pytest.mark.parametrize("robot", ["piper", "piper_h", "piper_l", "piper_x", "nero"])
def test_geometric_jacobian_matches_fk_differences(robot):
    mdh = get_mdh(robot)
    q = [0.1 * (i + 1) for i in range(len(mdh))]
    jac = jacobian_from_mdh(mdh, q)
    assert len(jac) == 6
    assert all(len(row) == len(q) for row in jac)
    h = 1e-6
    for j in range(len(q)):
        left, right = q.copy(), q.copy()
        left[j] -= h
        right[j] += h
        lo = fk_from_mdh(mdh, left)
        hi = fk_from_mdh(mdh, right)
        linear = [(hi[i] - lo[i]) / (2 * h) for i in range(3)]

        # R(q+h) R(q-h)^T measures the change in the base frame. Taking
        # differences of the returned Euler angles would give RPY rates.
        a, b = rpy_to_rot(*hi[3:]), rpy_to_rot(*lo[3:])
        angular = [
            sum(a[i][k] * b[r][k] - a[r][k] * b[i][k] for k in range(3)) / (4 * h)
            for i, r in ((2, 1), (0, 2), (1, 0))
        ]
        assert [row[j] for row in jac] == pytest.approx(linear + angular, abs=1e-8)
