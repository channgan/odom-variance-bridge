"""Contract tests for streaming residuals, persistence, and covariance output."""
from dataclasses import replace
import math
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from odom_variance_bridge.core import Estimator, FlightState, NoiseMapping, Sample, mocap_baseline_mm, pose_covariance


STEP_NS = 20_000_000
IDENTITY = (0.0, 0.0, 0.0, 1.0)
ZERO = (0.0, 0.0, 0.0)
COLD_BASELINE_CM = (0.12, 0.12, 0.02)


def flight(identifier="flight-one", *, armed=True, landed=False, stable=True, healthy=True):
    return FlightState(identifier, armed, landed, stable, healthy)


def sample(tick, motion=ZERO, velocity=ZERO, orientation=IDENTITY, frame="map"):
    elapsed = tick * STEP_NS / 1e9
    return Sample(
        time_ns=1_000_000_000 + tick * STEP_NS,
        position=tuple(value * elapsed for value in motion),
        orientation_xyzw=orientation,
        linear_velocity=velocity,
        frame_id=frame,
        child_frame_id="base_link",
    )


def stream(estimator, state, *, start=0, stop=60, motion=ZERO, velocity=ZERO,
           orientation=IDENTITY, frame="map"):
    return [estimator.process(sample(tick, motion, velocity, orientation, frame), state)
            for tick in range(start, stop)]


class StreamingTests(unittest.TestCase):
    def setUp(self):
        stack = TemporaryDirectory()
        self.addCleanup(stack.cleanup)
        self.path = Path(stack.name) / "baseline.json"

    def estimator(self, profile="aircraft-a", **settings):
        return Estimator(profile, self.path, **settings)

    def assert_vector(self, actual, expected, places=8):
        self.assertIsNotNone(actual)
        self.assertEqual(len(actual), len(expected))
        for axis, value in enumerate(expected):
            self.assertAlmostEqual(actual[axis], value, places=places)

    def test_rotates_child_velocity_into_pose_frame(self):
        yaw90 = (0.0, 0.0, math.sqrt(0.5), math.sqrt(0.5))
        points = stream(self.estimator(), flight(stable=False),
                        motion=(0.0, 2.0, 0.0), velocity=(2.0, 0.0, 0.0),
                        orientation=yaw90)
        self.assertIsNone(points[0].ratio)
        self.assert_vector(points[-1].baseline_cm, COLD_BASELINE_CM)
        self.assert_vector(points[-1].ratio, ZERO)

    def test_trapezoid_integrates_consecutive_irregular_samples(self):
        estimator = self.estimator()
        state = flight(stable=False)
        elapsed_ns = 0
        for i in range(80):
            elapsed_ns += (11, 23, 19, 27)[i % 4] * 1_000_000
            elapsed = elapsed_ns / 1e9
            point = Sample(1_000_000_000 + elapsed_ns, (elapsed ** 2, 0., 0.),
                           IDENTITY, (2 * elapsed, 0., 0.), "map", "base_link")
            result = estimator.process(point, state)
        self.assert_vector(result.ratio, ZERO)

    def test_short_stable_periods_do_not_make_complete_blocks(self):
        estimator = self.estimator(startup_delay_s=0.0)
        for i in range(300):
            # A pattern of 0.6 s stable followed by 0.6 s unsteady cannot
            # train even when enough stable time has accrued in the aggregate.
            state = flight(stable=i % 60 < 30)
            result = estimator.process(sample(i, (.1, .1, .1)), state)
        self.assertEqual(result.accepted_blocks, 0)
        self.assertFalse(self.path.exists())

    def test_cold_start_uses_separate_horizontal_and_vertical_anchors(self):
        # Without reported velocity, these slopes produce .12 cm horizontal
        # and .02 cm vertical discrepancies in each .1 s window.
        points = stream(self.estimator(), flight(stable=False), motion=(.012, .012, .002))
        self.assert_vector(points[-1].baseline_cm, COLD_BASELINE_CM)
        self.assert_vector(points[-1].ratio, (1.0, 1.0, 1.0))
        self.assertEqual(points[-1].accepted_blocks, 0)
        self.assertFalse(self.path.exists())

    def test_mocap_speed_baseline_interpolates_and_clamps(self):
        self.assert_vector(mocap_baseline_mm(0.), (.139820134, .072528239))
        self.assert_vector(mocap_baseline_mm(.5), (.683574749, .085249026))
        self.assert_vector(mocap_baseline_mm(3.), (1.615595493, .107053048))
        for invalid in (-.1, float('nan'), float('inf')):
            with self.assertRaises(ValueError):
                mocap_baseline_mm(invalid)

    def test_mocap_speed_mode_keeps_ratio_and_window_baseline_in_sync(self):
        self.path.write_text('saved calibration', encoding='utf-8')
        estimator = self.estimator(baseline_mode='mocap_speed_v1')
        points = stream(estimator, flight(), motion=(.51, 0., .002), velocity=(.5, 0., 0.))
        before = points[49]
        update, cached = points[50:52]
        self.assertIsNone(before.window_speed_mps)
        self.assertAlmostEqual(update.window_speed_mps, .5)
        self.assert_vector(update.baseline_cm, (.0683574749, .0683574749, .0085249026))
        horizontal_ratio = .1 / math.sqrt(2) / update.baseline_cm[0]
        self.assert_vector(update.ratio, (horizontal_ratio, horizontal_ratio, .02/update.baseline_cm[2]))
        self.assertEqual(update, cached)

        broken = estimator.process(sample(80, velocity=(.2, 0., 0.)), flight())
        self.assertIsNone(broken.ratio)
        self.assertIsNone(broken.window_speed_mps)
        later = stream(estimator, flight(), start=81, stop=260, motion=(.2, 0., 0.), velocity=(.2, 0., 0.))[-1]
        self.assertAlmostEqual(later.window_speed_mps, .2)
        self.assertEqual(later.accepted_blocks, 0)
        self.assertEqual(self.path.read_text(encoding='utf-8'), 'saved calibration')

    def test_third_nonoverlapping_block_saves_pending_and_switches_cold_baseline(self):
        estimator = self.estimator(startup_delay_s=0.0)
        motion = (.06, .08, .03)
        points = stream(estimator, flight(), stop=190, motion=motion)
        first = next(i for i, point in enumerate(points) if point.accepted_blocks == 3)
        self.assertGreaterEqual(first * STEP_NS, 3_000_000_000)
        self.assert_vector(points[first - 1].baseline_cm, COLD_BASELINE_CM)
        horizontal = math.sqrt((.6 ** 2 + .8 ** 2) / 2)
        expected = (horizontal, horizontal, .3)
        self.assert_vector(points[-1].baseline_cm, expected)
        self.assertTrue(self.path.is_file())

        # A newly constructed process must really load the pending value from disk.
        restarted = self.estimator(startup_delay_s=0.0)
        resumed = stream(restarted, flight(stable=False), start=190, stop=255, motion=motion)
        self.assert_vector(resumed[-1].baseline_cm, expected)
        self.assert_vector(resumed[-1].ratio, (.6 / horizontal, .8 / horizontal, 1.0))

    def test_vertical_baseline_below_old_floor_survives_restart(self):
        settings = dict(startup_delay_s=0.0)
        points = stream(self.estimator(**settings), flight(), stop=190, motion=(.005, .005, .001))
        self.assert_vector(points[-1].baseline_cm, (.10, .10, .02))
        restarted = stream(self.estimator(**settings), flight(stable=False), start=190, stop=255)
        self.assertEqual(restarted[-1].baseline_source, "pending")
        self.assert_vector(restarted[-1].baseline_cm, (.10, .10, .02))

    def test_healthy_landing_confirms_baseline_for_next_flight_and_profile_mismatch_does_not_reuse(self):
        first = self.estimator(startup_delay_s=0.0)
        stream(first, flight(), stop=180, motion=(.05, .05, .05))
        first.update_flight(flight(armed=False, landed=True, stable=False))

        next_session = stream(self.estimator(startup_delay_s=0.0),
                              flight("flight-two", stable=False), motion=(.05, .05, .05))
        self.assert_vector(next_session[-1].baseline_cm, (.5, .5, .5))
        self.assert_vector(next_session[-1].ratio, (1.0, 1.0, 1.0))

        changed_profile = stream(self.estimator(profile="aircraft-b"),
                                 flight("other-flight", stable=False), motion=(.05, .05, .05))
        self.assert_vector(changed_profile[-1].baseline_cm, COLD_BASELINE_CM)

    def test_fault_after_pending_write_preserves_old_confirmation(self):
        first = self.estimator(startup_delay_s=0.0)
        stream(first, flight(), stop=180, motion=(.05, .05, .05))
        first.update_flight(flight(armed=False, landed=True, stable=False))
        previous = self.path.read_bytes()

        second = self.estimator(startup_delay_s=0.0)
        session = flight("flight-two")
        trained = stream(second, session, start=180, stop=365, motion=(.06, .06, .06))
        self.assertEqual(trained[-1].accepted_blocks, 3)
        self.assert_vector(trained[-1].baseline_cm, (.5, .5, .5))
        self.assertNotEqual(self.path.read_bytes(), previous)

        second.update_flight(replace(session, healthy=False))
        # A later apparently clean landing cannot retroactively validate it.
        second.update_flight(replace(session, armed=False, landed=True, stable=False))
        third = stream(self.estimator(startup_delay_s=0.0), flight("flight-three", stable=False),
                       start=365, stop=425, motion=(.05, .05, .05))
        self.assert_vector(third[-1].baseline_cm, (.5, .5, .5))
        self.assert_vector(third[-1].ratio, (1.0, 1.0, 1.0))

    def test_gap_and_clock_reversal_restart_the_rolling_history(self):
        estimator = self.estimator()
        state = flight(stable=False)
        points = stream(estimator, state, stop=75, motion=(.1, .1, .1))
        self.assertIsNotNone(points[-1].ratio)
        after_gap = stream(estimator, state, start=100, stop=151, motion=(.012, .012, .002))
        self.assertIsNone(after_gap[0].ratio)
        self.assert_vector(after_gap[-1].ratio, (1.0, 1.0, 1.0))
        self.assertIsNone(estimator.process(sample(50), state).ratio)

    def test_bad_sample_does_not_emit_score(self):
        estimator = self.estimator()
        state = flight(stable=False)
        stream(estimator, state)
        bad = replace(sample(60), orientation_xyzw=(0., 0., 0., 0.))
        self.assertIsNone(estimator.process(bad, state).ratio)


class CovarianceTests(unittest.TestCase):
    def test_configured_sigma_mapping_squares_and_saturates(self):
        mapping = NoiseMapping(min_std_m=.05, max_std_m=.2, full_scale_ratio=3.)
        low, normal, high = mapping.variances((0., 1., 8.))
        self.assertAlmostEqual(low, .0025)
        self.assertAlmostEqual(normal, .0100)
        self.assertAlmostEqual(high, .0400)
        middle, _, _ = mapping.variances((2., 1., 1.))
        self.assertAlmostEqual(middle, .15 ** 2)

    def test_inflate_only_preserves_larger_position_and_other_state_covariance(self):
        matrix = [0.0] * 36
        for i, value in enumerate((.04, .01, .01, .2, .3, .4)):
            matrix[7*i] = value
        out = pose_covariance(matrix, (.01, .02, .03))
        for i, target in enumerate((.04, .02, .03, .2, .3, .4)):
            self.assertAlmostEqual(out[7 * i], target)
        self.assertEqual(matrix[7], .01)

    def test_explicit_replacement_scales_cross_covariance_and_remains_symmetric(self):
        matrix = [0.0] * 36
        for i in range(6):
            matrix[7*i] = .04
        matrix[1] = matrix[6] = .02
        matrix[3] = matrix[18] = .01
        out = pose_covariance(matrix, (.01, .16, .04), inflate_only=False)
        for i, target in ((0,.01), (7,.16), (14,.04), (21,.04)):
            self.assertAlmostEqual(out[i], target)
        self.assertAlmostEqual(out[1], .02)
        self.assertAlmostEqual(out[6], out[1])
        self.assertAlmostEqual(out[3], .005)
        self.assertAlmostEqual(out[18], out[3])
