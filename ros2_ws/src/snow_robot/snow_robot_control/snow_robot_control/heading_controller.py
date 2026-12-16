import math
from dataclasses import dataclass

from .controller import clamp


def wrap_angle(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


@dataclass(frozen=True)
class HeadingHoldConfig:
    kp: float = 1.2
    kd: float = 0.15
    deadband: float = math.radians(0.5)
    max_correction: float = 0.08
    max_correction_acceleration: float = 0.30


class HeadingHoldController:
    def __init__(self, config):
        self.config = config
        self.correction = 0.0

    def reset(self):
        self.correction = 0.0

    def update(
        self,
        reference,
        measured,
        measured_rate,
        dt,
        kp_scale=1.0,
        max_correction_scale=1.0,
    ):
        if dt <= 0.0:
            raise ValueError("dt must be positive")
        if kp_scale <= 0.0:
            raise ValueError("kp_scale must be positive")
        if max_correction_scale <= 0.0:
            raise ValueError("max_correction_scale must be positive")

        error = wrap_angle(reference - measured)
        proportional_error = (
            0.0 if abs(error) <= self.config.deadband else error
        )
        correction_limit = (
            self.config.max_correction * max_correction_scale
        )
        desired = clamp(
            self.config.kp * kp_scale * proportional_error
            - self.config.kd * measured_rate,
            -correction_limit,
            correction_limit,
        )
        maximum_step = self.config.max_correction_acceleration * dt
        self.correction = clamp(
            desired,
            self.correction - maximum_step,
            self.correction + maximum_step,
        )
        return self.correction, error
