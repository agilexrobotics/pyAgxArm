"""Offline interpolation of recorded Cartesian poses."""
import math

import pytest

from pyAgxArm.utiles.tf import interpolate_pose6, rpy_to_rot


def check_rotation(angles, expected):
    for actual, target in zip(rpy_to_rot(*angles), rpy_to_rot(*expected)):
        assert actual == pytest.approx(target, abs=1e-10)


def test_yaw_wrap_uses_short_arc():
    first = [1, 2, 3, 0, 0, math.radians(179)]
    last = [3, -2, 5, 0, 0, math.radians(-179)]
    position = interpolate_pose6(first, last, 0.25)
    assert position[:3] == pytest.approx([1.5, 1, 3.5])
    check_rotation(position[3:], [0, 0, math.radians(179.5)])


@pytest.mark.parametrize("sign", [-1, 1])
def test_pitch_lock_keeps_the_rotation(sign):
    first = [0, 0, 0, 0.3, sign * math.radians(80), 0.8]
    last = [0, 0, 0, 0.3, sign * math.radians(100), 0.8]
    midpoint = interpolate_pose6(first, last, 0.5)
    check_rotation(midpoint[3:], [0.3, sign * math.pi / 2, 0.8])


def test_equivalent_rotations_and_unmodified_endpoints():
    first = [1, 2, 3, 0.1, 0.2, 0.3]
    last = [1, 2, 3, 0.1, 0.2, 0.3 + 2 * math.pi]
    for t, expected in [(0, first), (1, last)]:
        result = interpolate_pose6(first, last, t)
        assert result == expected
        assert result is not expected
    check_rotation(interpolate_pose6(first, last, 0.5)[3:], first[3:])


@pytest.mark.parametrize("fraction", [-0.01, 1.01, float("inf"), float("nan")])
def test_rejects_extrapolation(fraction):
    with pytest.raises(ValueError):
        interpolate_pose6([0] * 6, [0] * 6, fraction)


@pytest.mark.parametrize("invalid", [[0] * 5, [0] * 7, [float("inf")] * 6, [float("nan")] * 6])
def test_checks_both_samples_even_at_endpoints(invalid):
    with pytest.raises(ValueError):
        interpolate_pose6(invalid, [0] * 6, 1)
    with pytest.raises(ValueError):
        interpolate_pose6([0] * 6, invalid, 0)
