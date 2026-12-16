import math
from dataclasses import dataclass

from .controller import clamp


@dataclass(frozen=True)
class AngleProfileConfig:
    kp: float = 1.5
    max_rate: float = 0.10
    min_rate: float = 0.025
    tolerance: float = math.radians(0.5)


class AngleRateProfile:
    def __init__(self, config):
        self.config = config

    def command(self, remaining_angle):
        config = self.config
        if abs(remaining_angle) <= config.tolerance:
            return 0.0
        magnitude = clamp(
            config.kp * abs(remaining_angle),
            config.min_rate,
            config.max_rate,
        )
        return math.copysign(magnitude, remaining_angle)
