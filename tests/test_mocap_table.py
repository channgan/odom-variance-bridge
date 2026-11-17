import math
import unittest

from odom_variance_bridge.mocap_table import (
    horizontal_variance_multiplier, vertical_variance_multiplier, position_variances_m2,
)


class MocapTableTests(unittest.TestCase):
    def test_default_floor_is_anchored_at_motion_capture_residual(self):
        for residual_mm in (0, 0.2, 1.0, 1.2):
            with self.subTest(residual_mm=residual_mm):
                multiplier = horizontal_variance_multiplier(residual_mm)
                self.assertEqual(multiplier, 0.01)
                self.assertAlmostEqual(math.sqrt(0.01 * multiplier), 0.01)

    def test_v4_interpolates_from_motion_capture_anchor_to_first_measured_bin(self):
        def lookup(value):
            return horizontal_variance_multiplier(value, version="v4")
        midpoint = (1.2 + 3.669037) / 2
        self.assertAlmostEqual(lookup(midpoint),
                               (0.01 + 0.817017) / 2)
        self.assertGreater(lookup(1.200001), 0.01)
        for residual_mm in (3.669037, 4.767058, 5.946629, 50):
            with self.subTest(residual_mm=residual_mm):
                self.assertEqual(lookup(residual_mm),
                                 horizontal_variance_multiplier(residual_mm, version="v3"))

    def test_v3_remains_available_for_old_replays(self):
        multiplier = horizontal_variance_multiplier(1.2, version="v3")
        self.assertAlmostEqual(10 * math.sqrt(multiplier), 5.233966246830692)

    def test_v3_normalizes_mean_squared_position_error(self):
        def lookup(value):
            return horizontal_variance_multiplier(value, version="v3")
        self.assertEqual(lookup(0), 0.01)
        self.assertAlmostEqual(lookup(3.669037),
                               390.11875699 / 477.49184301, places=6)
        self.assertEqual(lookup(4.767058), 1.0)
        self.assertAlmostEqual(lookup(5.946629),
                               633.95253478 / 477.49184301, places=6)
        self.assertEqual(lookup(50), 1.327672)

    def test_v2_reaches_one_centimeter_floor_and_uses_measured_lower_knot(self):
        def lookup(value):
            return horizontal_variance_multiplier(value, version="v2")
        floor_variance = 0.01 * lookup(0)
        self.assertAlmostEqual(math.sqrt(floor_variance), 0.01)
        self.assertAlmostEqual(lookup(3.669037), 0.421591)
        self.assertAlmostEqual(lookup(3.669037 / 2), 0.2157955)
        self.assertAlmostEqual(lookup((3.669037 + 4.767058) / 2), 0.7107955)
        self.assertEqual(lookup(4.767058), 1.0)
        self.assertAlmostEqual(lookup(5.946629), 1.278731)
        self.assertEqual(lookup(50), 1.278731)

    def test_v1_remains_available_for_old_replays(self):
        self.assertEqual(horizontal_variance_multiplier(0, version="v1"), 1.0)
        self.assertEqual(horizontal_variance_multiplier(3.669037, version="v1"), 1.0)
        self.assertAlmostEqual(horizontal_variance_multiplier(5.36, version="v1"), 1.1401114, places=6)

    def test_interpolates_variance_multiplier(self):
        midpoint = (4.767058 + 5.946629) / 2
        self.assertAlmostEqual(horizontal_variance_multiplier(midpoint), (1 + 1.327672) / 2)

    def test_rejects_invalid_rms(self):
        for value in (-1, math.nan, math.inf):
            with self.subTest(value=value), self.assertRaises(ValueError):
                horizontal_variance_multiplier(value)

    def test_rejects_unknown_version(self):
        with self.assertRaises(ValueError):
            horizontal_variance_multiplier(0, version="v6")


class VerticalMocapTableTests(unittest.TestCase):
    def test_vertical_reference_gives_one_centimeter_standard_deviation(self):
        for residual_mm in (0, 0.1, 0.2):
            with self.subTest(residual_mm=residual_mm):
                variance = position_variances_m2(1.2, residual_mm)[2]
                self.assertAlmostEqual(variance, 0.0001)
                self.assertAlmostEqual(math.sqrt(variance), 0.01)
        self.assertEqual(position_variances_m2(1.2, 0.2), (0.0001, 0.0001, 0.0001))

    def test_vertical_interpolation_pooled_bins_and_saturation(self):
        def lookup(value):
            return vertical_variance_multiplier(value, version="v1")
        self.assertAlmostEqual(lookup((0.2 + 2.981216) / 2), 0.505)
        self.assertEqual(lookup(2.981216), 1.0)
        self.assertEqual(lookup((2.981216 + 4.153908) / 2), 1.0)
        self.assertEqual(lookup(4.153908), 1.0)
        self.assertAlmostEqual(lookup((4.153908 + 6.194796) / 2), (1 + 1.477431) / 2)
        self.assertEqual(lookup(6.194796), 1.477431)
        self.assertEqual(lookup(50), 1.477431)
        self.assertAlmostEqual(position_variances_m2(1.2, 50, vertical_version="v1")[2], 0.01477431)

    def test_each_direction_changes_only_its_own_position_variance(self):
        low = position_variances_m2(1.2, 0.2)
        horizontal = position_variances_m2(4.767058, 0.2)
        vertical = position_variances_m2(1.2, 4.153908)
        self.assertEqual(horizontal, (0.01, 0.01, low[2]))
        self.assertEqual(vertical, (low[0], low[1], 0.01))

    def test_axis_and_version_caches_do_not_mix(self):
        for _ in range(2):
            self.assertEqual(horizontal_variance_multiplier(0.2, version="v1"), 1.)
            self.assertEqual(vertical_variance_multiplier(0.2, version="v1"), .01)
            self.assertEqual(horizontal_variance_multiplier(1.2, version="v4"), .01)
        self.assertEqual(position_variances_m2(0.2, 0.2, horizontal_version="v1"),
                         (.01, .01, .0001))

    def test_vertical_rejects_bad_inputs_and_unknown_versions(self):
        for value in (-1, math.nan, math.inf, -math.inf):
            with self.subTest(value=value):
                with self.assertRaises(ValueError):
                    vertical_variance_multiplier(value)
                with self.assertRaises(ValueError):
                    position_variances_m2(1.2, value)
                with self.assertRaises(ValueError):
                    position_variances_m2(value, 0.2)
        for version in ("v3", "v4", "missing"):
            with self.subTest(version=version), self.assertRaises(ValueError):
                vertical_variance_multiplier(0.2, version=version)


class ExtrapolatedMocapTableTests(unittest.TestCase):
    def test_known_extrapolated_standard_deviations(self):
        expected = ((10., 15.664145036530384, 15.386987000186576),
                    (15., 19.60255095480351, 18.807601018760536))
        for residual, horizontal_cm, vertical_cm in expected:
            with self.subTest(residual_mm=residual):
                x, y, z = position_variances_m2(residual, residual)
                self.assertEqual(x, y)
                self.assertAlmostEqual(100*math.sqrt(x), horizontal_cm, places=10)
                self.assertAlmostEqual(100*math.sqrt(z), vertical_cm, places=10)

    def test_cap_is_twenty_centimeter_sigma_not_variance(self):
        for lookup, threshold in (
                (horizontal_variance_multiplier, 15.566616705046513),
                (vertical_variance_multiplier, 16.978094112757653)):
            with self.subTest(lookup=lookup.__name__):
                self.assertLess(lookup(threshold-.001), 4.)
                self.assertAlmostEqual(lookup(threshold), 4., places=13)
                self.assertEqual(lookup(threshold+.001), 4.)
                self.assertEqual(lookup(1e300), 4.)
        self.assertEqual(position_variances_m2(50, 50), (.04, .04, .04))
        self.assertEqual(math.sqrt(position_variances_m2(50,50)[2]), .2)

    def test_measured_region_is_unchanged_and_old_versions_remain_saturated(self):
        for lookup, old_version, last_knot in (
                (horizontal_variance_multiplier, 'v4', 5.946629),
                (vertical_variance_multiplier, 'v1', 6.194796)):
            for step in range(101):
                residual = last_knot*step/100
                with self.subTest(lookup=lookup.__name__, residual_mm=residual):
                    self.assertEqual(lookup(residual), lookup(residual, version=old_version))
        self.assertEqual(horizontal_variance_multiplier(50, version='v4'), 1.327672)
        self.assertEqual(vertical_variance_multiplier(50, version='v1'), 1.477431)

    def test_multiplier_slope_is_continuous_across_final_measured_knot(self):
        for lookup, last_knot, last_multiplier, slope in (
                (horizontal_variance_multiplier, 5.946629, 1.327672, 0.2777891284204172),
                (vertical_variance_multiplier, 6.194796, 1.477431, 0.2339329742739435)):
            with self.subTest(lookup=lookup.__name__):
                self.assertEqual(lookup(last_knot), last_multiplier)
                for offset in (-.01, .01, 1.):
                    self.assertAlmostEqual(lookup(last_knot+offset),
                                           last_multiplier+slope*offset, places=12)

    def test_independent_axes_with_extrapolation(self):
        low = position_variances_m2(1.2, .2)
        self.assertEqual(position_variances_m2(50, .2), (.04, .04, low[2]))
        self.assertEqual(position_variances_m2(1.2, 50), (low[0], low[1], .04))
