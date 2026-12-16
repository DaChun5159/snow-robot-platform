import pytest

from snow_robot_control.controller import ControllerConfig, YawRateController


def make_controller(**overrides):
    values = {
        "feedforward_gain": 1.0,
        "kp": 0.8,
        "ki": 0.15,
        "integral_limit": 0.2,
        "max_target_rate": 0.3,
        "max_output": 0.35,
        "max_output_acceleration": 10.0,
    }
    values.update(overrides)
    return YawRateController(ControllerConfig(**values))


def test_feedforward_gain_scales_target():
    controller = make_controller(
        feedforward_gain=1.2,
        kp=0.0,
        ki=0.0,
    )
    assert controller.update(0.1, 0.1, 0.1) == pytest.approx(0.12)


def test_positive_rate_error_increases_output():
    controller = make_controller()
    output = controller.update(0.1, 0.07, 0.02)
    assert output > 0.1


def test_negative_rate_error_decreases_output():
    controller = make_controller()
    output = controller.update(-0.1, -0.07, 0.02)
    assert output < -0.1


def test_output_limit_and_slew_rate_are_applied():
    controller = make_controller(
        kp=10.0,
        max_output=0.2,
        max_output_acceleration=1.0,
    )
    assert controller.update(0.3, 0.0, 0.1) == pytest.approx(0.1)
    assert controller.update(0.3, 0.0, 0.1) == pytest.approx(0.2)


def test_integral_is_limited():
    controller = make_controller(
        kp=0.0,
        ki=1.0,
        integral_limit=0.05,
        max_output=1.0,
    )
    for _ in range(20):
        output = controller.update(0.1, 0.0, 0.1)
    assert controller.integral == pytest.approx(0.05)
    assert output == pytest.approx(0.15)


def test_reset_clears_integral_and_output():
    controller = make_controller()
    controller.update(0.1, 0.0, 0.1)
    controller.reset()
    assert controller.integral == 0.0
    assert controller.output == 0.0


def test_nonpositive_dt_is_rejected():
    controller = make_controller()
    with pytest.raises(ValueError):
        controller.update(0.1, 0.0, 0.0)
