import math
import unittest

from odom_variance_bridge.mocap_table import horizontal_variance_multiplier


class MocapTableTests(unittest.TestCase):
    def test_v2_reaches_one_centimeter_floor_and_uses_measured_lower_knot(self):
        floor_variance = 0.01 * horizontal_variance_multiplier(0)
        self.assertAlmostEqual(math.sqrt(floor_variance), 0.01)
        self.assertAlmostEqual(horizontal_variance_multiplier(3.669037), 0.421591)
        self.assertAlmostEqual(horizontal_variance_multiplier(3.669037 / 2), 0.2157955)
        self.assertAlmostEqual(horizontal_variance_multiplier((3.669037 + 4.767058) / 2), 0.7107955)
        self.assertEqual(horizontal_variance_multiplier(4.767058), 1.0)
        self.assertAlmostEqual(horizontal_variance_multiplier(5.946629), 1.278731)
        self.assertEqual(horizontal_variance_multiplier(50), 1.278731)

    def test_v1_remains_available_for_old_replays(self):
        self.assertEqual(horizontal_variance_multiplier(0, version="v1"), 1.0)
        self.assertEqual(horizontal_variance_multiplier(3.669037, version="v1"), 1.0)
        self.assertAlmostEqual(horizontal_variance_multiplier(5.36, version="v1"), 1.1401114, places=6)

    def test_interpolates_variance_multiplier(self):
        self.assertAlmostEqual(horizontal_variance_multiplier(5.36), 1.1401114, places=6)

    def test_rejects_invalid_rms(self):
        for value in (-1, math.nan, math.inf):
            with self.subTest(value=value), self.assertRaises(ValueError):
                horizontal_variance_multiplier(value)

    def test_rejects_unknown_version(self):
        with self.assertRaises(ValueError):
            horizontal_variance_multiplier(0, version="v3")
