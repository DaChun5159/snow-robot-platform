import math

import pytest

from snow_robot_control.heading_controller import HeadingHoldConfig
from snow_robot_control.heading_controller import HeadingHoldController
from snow_robot_control.heading_controller import wrap_angle


def make_controller(**overrides):
    values = {
        "kp": 1.0,
        "kd": 0.0,
        "deadband": math.radians(0.5),
        "max_correction": 0.08,
        "max_correction_acceleration": 10.0,
    }
    values.update(overrides)
    return HeadingHoldController(HeadingHoldConfig(**values))


def test_wrap_angle_uses_shortest_direction():
    assert wrap_angle(math.radians(358.0)) == pytest.approx(
        math.radians(-2.0)
    )
    assert wrap_angle(math.radians(-358.0)) == pytest.approx(
        math.radians(2.0)
    )


def test_positive_heading_error_commands_left_correction():
    controller = make_controller()
    correction, error = controller.update(
        math.radians(10.0),
        math.radians(8.0),
        0.0,
        0.1,
    )
    assert error == pytest.approx(math.radians(2.0))
    assert correction > 0.0


def test_negative_heading_error_commands_right_correction():
    controller = make_controller()
    correction, error = controller.update(
        math.radians(8.0),
        math.radians(10.0),
        0.0,
        0.1,
    )
    assert error == pytest.approx(math.radians(-2.0))
    assert correction < 0.0


def test_deadband_removes_proportional_correction():
    controller = make_controller()
    correction, _ = controller.update(
        0.0,
        math.radians(0.3),
        0.0,
        0.1,
    )
    assert correction == 0.0


def test_yaw_rate_damping_opposes_measured_rotation():
    controller = make_controller(kp=0.0, kd=0.2)
    correction, _ = controller.update(0.0, 0.0, 0.1, 0.1)
    assert correction == pytest.approx(-0.02)


def test_correction_limit_and_slew_rate_are_applied():
    controller = make_controller(
        kp=10.0,
        max_correction=0.08,
        max_correction_acceleration=0.2,
    )
    correction, _ = controller.update(1.0, 0.0, 0.0, 0.1)
    assert correction == pytest.approx(0.02)
    for _ in range(10):
        correction, _ = controller.update(1.0, 0.0, 0.0, 0.1)
    assert correction == pytest.approx(0.08)


def test_reset_clears_previous_correction():
    controller = make_controller()
    controller.update(1.0, 0.0, 0.0, 0.1)
    controller.reset()
    assert controller.correction == 0.0


def test_nonpositive_dt_is_rejected():
    controller = make_controller()
    with pytest.raises(ValueError):
        controller.update(0.0, 0.0, 0.0, 0.0)


def test_adaptive_scales_raise_gain_and_correction_limit():
    fixed = make_controller(
        kp=1.0,
        max_correction=0.08,
        max_correction_acceleration=10.0,
    )
    adaptive = make_controller(
        kp=1.0,
        max_correction=0.08,
        max_correction_acceleration=10.0,
    )
    fixed_correction, _ = fixed.update(0.06, 0.0, 0.0, 0.1)
    adaptive_correction, _ = adaptive.update(
        0.06,
        0.0,
        0.0,
        0.1,
        kp_scale=1.2,
        max_correction_scale=1.25,
    )
    assert fixed_correction == pytest.approx(0.06)
    assert adaptive_correction == pytest.approx(0.072)


def test_invalid_adaptive_scales_are_rejected():
    controller = make_controller()
    with pytest.raises(ValueError):
        controller.update(0.0, 0.0, 0.0, 0.1, kp_scale=0.0)
    with pytest.raises(ValueError):
        controller.update(
            0.0,
            0.0,
            0.0,
            0.1,
            max_correction_scale=0.0,
        )
