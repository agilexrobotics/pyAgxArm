import math

import pytest

from pyAgxArm.utiles.validator import Validator


@pytest.mark.parametrize("invalid", [math.nan, math.inf, -math.inf])
@pytest.mark.parametrize("side", [0, 1])
def test_clamp_rejects_nonfinite_joint_limit(side, invalid):
    limits = [[-1.0, 1.0], [-0.5, 0.5]]
    limits[1][side] = invalid
    with pytest.raises(ValueError, match=r"limits\[1\]"):
        Validator.clamp_joints([0.0, 2.0], 2, limits)


def test_clamp_preserves_finite_and_fixed_joint_limits():
    joints = [-2.0, 0.25, 0.0, 2.0]
    limits = [[-1, 1], [-0.5, 0.5], [0.1, 0.1], [-1, 1]]
    assert Validator.clamp_joints(joints, 4, limits) == [-1, 0.25, 0.1, 1]
    assert Validator.clamp_joints(joints, 4) == joints
