import math

import pytest

from snow_robot_control.angle_controller import AngleProfileConfig
from snow_robot_control.angle_controller import AngleRateProfile


@pytest.fixture
def profile():
    return AngleRateProfile(
        AngleProfileConfig(
            kp=1.5,
            max_rate=0.1,
            min_rate=0.025,
            tolerance=math.radians(0.5),
        )
    )


def test_large_positive_error_uses_maximum_rate(profile):
    assert profile.command(math.radians(30.0)) == pytest.approx(0.1)


def test_large_negative_error_uses_negative_maximum_rate(profile):
    assert profile.command(math.radians(-30.0)) == pytest.approx(-0.1)


def test_midrange_error_uses_proportional_rate(profile):
    error = math.radians(2.0)
    assert profile.command(error) == pytest.approx(1.5 * error)


def test_small_error_above_tolerance_uses_minimum_rate(profile):
    assert profile.command(math.radians(0.6)) == pytest.approx(0.025)


def test_error_inside_tolerance_returns_zero(profile):
    assert profile.command(math.radians(0.4)) == 0.0
