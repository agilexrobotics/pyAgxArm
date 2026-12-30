"""Check rotation equivalence rather than a particular Euler representation."""
import math

import pytest

from pyAgxArm.utiles.tf import euler_convert_quat, quat_to_euler, rpy_to_rot


@pytest.mark.parametrize("pitch", [math.pi / 2, -math.pi / 2])
@pytest.mark.parametrize("sign", [1, -1])
def test_pitch_lock_preserves_the_observable_rotation(pitch, sign):
    angles = (0.3, pitch, 0.7)
    quat = [sign * v for v in euler_convert_quat(*angles)]
    result = quat_to_euler(quat, epsilon_deg=0)
    for actual, expected in zip(rpy_to_rot(*result), rpy_to_rot(*angles)):
        assert actual == pytest.approx(expected, abs=1e-10)


def test_default_pitch_limit_remains_in_effect():
    quat = euler_convert_quat(0.3, math.pi / 2, 0.7)
    _, pitch, _ = quat_to_euler(quat)
    assert pitch == pytest.approx(math.radians(89.99))
