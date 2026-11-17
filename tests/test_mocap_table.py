import math
import unittest

from odom_variance_bridge.mocap_table import horizontal_variance_multiplier


class MocapTableTests(unittest.TestCase):
    def test_lower_region_and_upper_endpoint(self):
        self.assertEqual(horizontal_variance_multiplier(0), 1.0)
        self.assertEqual(horizontal_variance_multiplier(3.669037), 1.0)
        self.assertEqual(horizontal_variance_multiplier(4.767058), 1.0)
        self.assertAlmostEqual(horizontal_variance_multiplier(5.946629), 1.278731)
        self.assertEqual(horizontal_variance_multiplier(50), 1.278731)

    def test_interpolates_variance_multiplier(self):
        self.assertAlmostEqual(horizontal_variance_multiplier(5.36), 1.1401114, places=6)

    def test_rejects_invalid_rms(self):
        for value in (-1, math.nan, math.inf):
            with self.subTest(value=value), self.assertRaises(ValueError):
                horizontal_variance_multiplier(value)
