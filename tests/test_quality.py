"""Contract tests for alarm persistence and output covariance floors."""
import math
import unittest

from odom_variance_bridge.quality import (
    QUALITY_DEFAULTS, QualityDecision, QualityMonitor, guarded_variances,
)


NORMAL = (1.0, 1.0, 1.0)
LOW_CM = (0.2, 0.2, 0.2)


class QualityMonitorTests(unittest.TestCase):
    def setUp(self):
        self.monitor = QualityMonitor()

    def update(self, t, ratio=NORMAL, residual=LOW_CM, **kwargs):
        kwargs.setdefault("airborne", True)
        kwargs.setdefault("healthy", True)
        return self.monitor.update(t, ratio, residual, **kwargs)

    def test_defaults_are_exposed_and_match_constructor(self):
        self.assertEqual(self.monitor.parameters, QUALITY_DEFAULTS)
        self.assertEqual(QualityMonitor(**QUALITY_DEFAULTS).parameters, QUALITY_DEFAULTS)

    def test_warning_requires_continuous_hold_on_any_axis(self):
        for t in (0.0, 0.1, 0.2):
            self.assertEqual(self.update(t, (1.0, 2.0, 1.0)).level, "ok")
        decision = self.update(0.3, (1.0, 2.0, 1.0))
        self.assertEqual(decision.level, "warning")
        self.assertTrue(decision.warning)
        self.assertFalse(decision.critical)

    def test_short_spikes_do_not_accumulate_dwell(self):
        for t in (0.0, 0.1):
            self.assertEqual(self.update(t, (3.1, 1.0, 1.0)).level, "ok")
        self.assertEqual(self.update(0.2).level, "ok")
        for t in (0.3, 0.4):
            self.assertEqual(self.update(t, (3.1, 1.0, 1.0)).level, "ok")
        self.assertEqual(self.update(0.5).level, "ok")

    def test_absolute_critical_is_independent_of_learned_baseline(self):
        for t in (0.0, 0.1):
            self.assertEqual(self.update(t, residual=(0.1, 0.1, 3.0)).level, "ok")
        decision = self.update(0.2, residual=(0.1, 0.1, 3.0))
        self.assertEqual(decision.level, "error")
        self.assertTrue(decision.critical)

    def test_warning_can_escalate_to_critical(self):
        for i in range(4):
            decision = self.update(i / 10.0, (2.1, 1.0, 1.0))
        self.assertEqual(decision.level, "warning")
        for i in range(4, 7):
            decision = self.update(i / 10.0, (3.1, 1.0, 1.0))
        self.assertEqual(decision.level, "error")

    def test_recovery_needs_both_thresholds_for_full_duration(self):
        for i in range(3):
            self.update(i / 10.0, (4.0, 1.0, 1.0))
        for i in range(3, 30):
            self.assertEqual(self.update(i / 10.0, (1.5, 1.0, 1.0)).level, "error")
        for i in range(30, 57):
            self.assertEqual(self.update(i / 10.0, residual=(1.5, 0.0, 0.0)).level, "error")
        for i in range(57, 77):
            self.assertEqual(self.update(i / 10.0).level, "error")
        self.assertEqual(self.update(7.7).level, "ok")

    def test_recovery_is_interrupted_by_another_spike(self):
        self.update(0.0, fault=True)
        for i in range(1, 20):
            self.update(i / 10.0)
        self.assertEqual(self.update(2.0, (2.0, 1.0, 1.0)).level, "degraded")
        for i in range(21, 41):
            self.assertEqual(self.update(i / 10.0).level, "degraded")
        self.assertEqual(self.update(4.1).level, "ok")

    def test_startup_missing_rms_is_warming_but_later_loss_degrades(self):
        self.assertEqual(self.update(0.0, None, None).level, "warming")
        self.assertEqual(self.update(0.1).level, "ok")
        self.assertEqual(self.update(0.2, None, None).level, "degraded")
        for i in range(3, 30):
            self.assertEqual(self.update(i / 10.0, None, None).level, "degraded")

    def test_missing_rms_does_not_clear_an_alarm_created_during_startup(self):
        self.assertTrue(self.update(0.0, None, None, fault=True).critical)
        self.assertEqual(self.update(0.1, None, None).level, "degraded")

    def test_unknown_flight_and_bad_health_degrade_while_airborne(self):
        self.assertEqual(self.update(0.0, None, None, airborne=None).level, "warming")
        self.assertEqual(self.update(0.1).level, "ok")
        self.assertEqual(self.update(0.2, airborne=None).reason, "flight_state_unknown")
        self.assertTrue(self.update(0.3, airborne=None).critical)
        self.assertEqual(self.update(0.4, healthy=False).reason, "unhealthy")
        self.assertEqual(self.update(0.5, healthy=None).reason, "unhealthy")

    def test_stale_gap_cannot_complete_dwell_or_recovery(self):
        self.update(0.0, (2.1, 1.0, 1.0))
        self.update(0.1, (2.1, 1.0, 1.0))
        decision = self.update(0.5, (2.1, 1.0, 1.0))
        self.assertEqual(decision.level, "degraded")
        self.assertEqual(decision.reason, "update_gap")
        self.update(0.6)
        self.assertEqual(self.update(3.0).level, "degraded")
        for i in range(31, 51):
            self.assertEqual(self.update(i / 10.0).level, "degraded")
        self.assertEqual(self.update(5.1).level, "ok")

    def test_clock_reversal_duplicates_and_nonfinite_degrade_after_valid_data(self):
        for next_time, reason in ((0.9, "time_nonmonotonic"),
                                  (1.0, "time_nonmonotonic"),
                                  (math.nan, "time_invalid"),
                                  (math.inf, "time_invalid")):
            with self.subTest(next_time=next_time):
                self.monitor.reset()
                self.update(1.0)
                decision = self.update(next_time)
                self.assertEqual(decision.level, "degraded")
                self.assertEqual(decision.reason, reason)

    def test_invalid_values_are_never_treated_as_good_quality(self):
        for bad in ((math.nan, 0.0, 0.0), (0.0, math.inf, 0.0),
                    (-1.0, 1.0, 1.0), (1.0, 1.0), "bad"):
            for is_ratio in (True, False):
                with self.subTest(bad=bad, is_ratio=is_ratio):
                    self.monitor.reset()
                    decision = self.update(0.0, bad if is_ratio else NORMAL,
                                           LOW_CM if is_ratio else bad)
                    self.assertEqual(decision.level, "degraded")

    def test_landing_and_explicit_reset_start_new_flight(self):
        self.update(10.0, fault=True)
        self.assertEqual(self.update(10.1, airborne=False).reason, "not_airborne")
        self.assertEqual(self.update(0.0, None, None).level, "warming")
        self.assertEqual(self.update(0.1).level, "ok")
        self.update(0.2, healthy=False)
        self.monitor.reset()
        self.assertEqual(self.update(0.0).level, "ok")

    def test_invalid_parameters_are_rejected(self):
        for overrides in ({"warn_hold_s": 0.0}, {"warning_ratio": math.nan},
                          {"max_update_gap_s": -0.1}, {"recover_ratio": 2.0},
                          {"critical_abs_cm": 1.0}, {"recover_abs_cm": 2.0}):
            with self.subTest(overrides=overrides):
                with self.assertRaises(ValueError):
                    QualityMonitor(**overrides)


class GuardedVariancesTests(unittest.TestCase):
    @staticmethod
    def decision(level):
        return QualityDecision(level, level == "degraded", level == "warning",
                               level in ("error", "degraded"), "test")

    def test_normal_preserves_none_and_suggested_values(self):
        for level in ("warming", "ok"):
            self.assertIsNone(guarded_variances(None, self.decision(level)))
            self.assertEqual(guarded_variances((0.001, 0.02, 0.07), self.decision(level)),
                             (0.001, 0.02, 0.07))

    def test_floors_are_variances_and_never_reduce_suggested_values(self):
        original = (0.001, 0.02, 0.07)
        warning = guarded_variances(original, self.decision("warning"))
        self.assertAlmostEqual(warning[0], 0.01)
        self.assertEqual(warning[1:], original[1:])
        for level in ("error", "degraded"):
            result = guarded_variances(original, self.decision(level))
            for i in range(3):
                self.assertGreaterEqual(result[i], warning[i])
            self.assertAlmostEqual(result[0], 0.04)
            self.assertAlmostEqual(result[1], 0.04)
            self.assertEqual(result[2], original[2])

    def test_fault_with_missing_suggestion_still_has_floor(self):
        for level, expected in (("warning", 0.01), ("error", 0.04), ("degraded", 0.04)):
            result = guarded_variances(None, self.decision(level))
            for item in result:
                self.assertAlmostEqual(item, expected)

    def test_custom_floors_and_invalid_values(self):
        result = guarded_variances(None, self.decision("error"),
                                   warning_std_m=0.15, critical_std_m=0.3)
        self.assertEqual(result, (0.09, 0.09, 0.09))
        for kwargs in ({"warning_std_m": 0}, {"critical_std_m": math.nan},
                       {"warning_std_m": 0.3, "critical_std_m": 0.2}):
            with self.subTest(kwargs=kwargs), self.assertRaises(ValueError):
                guarded_variances(None, self.decision("ok"), **kwargs)
        for values in ((math.nan, 0.0, 0.0), (-0.1, 0.0, 0.0), (1.0, 2.0)):
            with self.subTest(values=values), self.assertRaises(ValueError):
                guarded_variances(values, self.decision("warning"))


if __name__ == "__main__":
    unittest.main()
