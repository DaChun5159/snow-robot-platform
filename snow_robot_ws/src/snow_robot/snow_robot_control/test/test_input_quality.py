import math
import unittest

from snow_robot_control.input_quality import (
    measurement_is_fresh,
    normalized_yaw,
)


class InputQualityTest(unittest.TestCase):
    def test_scaled_quaternion_and_sign_have_same_yaw(self):
        yaw = 0.4
        q = (0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2))
        for scale in (1.0, -1.0, 1e300, 1e-300):
            self.assertAlmostEqual(
                normalized_yaw(tuple(v * scale for v in q)), yaw
            )

    def test_zero_and_nonfinite_quaternions_are_rejected(self):
        for q in (
            (0.0, 0.0, 0.0, 0.0),
            (0.0, 0.0, math.nan, 1.0),
            (0.0, 0.0, 0.0, math.inf),
        ):
            with self.assertRaises(ValueError):
                normalized_yaw(q)

    def test_measurement_age_uses_header_not_just_arrival(self):
        self.assertTrue(
            measurement_is_fresh(1_000_000_000, 1_100_000_000, 0.2)
        )
        self.assertFalse(
            measurement_is_fresh(1_000_000_000, 1_500_000_000, 0.2)
        )
        self.assertFalse(measurement_is_fresh(0, 1_100_000_000, 0.2))
        self.assertFalse(
            measurement_is_fresh(1_200_000_000, 1_100_000_000, 0.2)
        )


if __name__ == "__main__":
    unittest.main()
