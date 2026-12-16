from dataclasses import dataclass


def clamp(value, lower, upper):
    return max(lower, min(upper, value))


@dataclass(frozen=True)
class ControllerConfig:
    feedforward_gain: float = 1.2
    kp: float = 0.8
    ki: float = 0.15
    integral_limit: float = 0.20
    max_target_rate: float = 0.30
    max_output: float = 0.35
    max_output_acceleration: float = 0.50


class YawRateController:
    def __init__(self, config):
        self.config = config
        self.integral = 0.0
        self.output = 0.0

    def reset(self):
        self.integral = 0.0
        self.output = 0.0

    def update(self, target_rate, measured_rate, dt):
        if dt <= 0.0:
            raise ValueError("dt must be positive")

        config = self.config
        target = clamp(
            target_rate,
            -config.max_target_rate,
            config.max_target_rate,
        )
        error = target - measured_rate
        candidate_integral = clamp(
            self.integral + error * dt,
            -config.integral_limit,
            config.integral_limit,
        )
        feedforward = config.feedforward_gain * target
        candidate = feedforward + config.kp * error + config.ki * candidate_integral
        saturated = clamp(candidate, -config.max_output, config.max_output)

        saturation_relieved = (
            candidate > config.max_output and error < 0.0
        ) or (
            candidate < -config.max_output and error > 0.0
        )
        if candidate == saturated or saturation_relieved:
            self.integral = candidate_integral

        desired = clamp(
            feedforward + config.kp * error + config.ki * self.integral,
            -config.max_output,
            config.max_output,
        )
        maximum_step = config.max_output_acceleration * dt
        self.output = clamp(
            desired,
            self.output - maximum_step,
            self.output + maximum_step,
        )
        return self.output
