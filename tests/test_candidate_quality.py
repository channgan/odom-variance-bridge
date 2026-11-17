"""Calibration quality and fault lifecycle contracts through streaming samples."""
from dataclasses import replace
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from odom_variance_bridge.core import Estimator, FlightState, Sample


class Replay:
    """Zero reported velocity, controlled displacement residual per 100 ms."""

    def __init__(self, estimator, flight_id="flight-one"):
        self.estimator = estimator
        self.state = FlightState(flight_id, True, False, True, True)
        self.time_ns = 1_000_000_000
        self.position = [0., 0., 0.]
        self.frame = "map"
        self.result = estimator.process(self.sample(), self.state)

    def sample(self):
        return Sample(self.time_ns, tuple(self.position), (0., 0., 0., 1.),
                      (0., 0., 0.), self.frame, "body")

    def blocks(self, horizontal, vertical=None):
        if vertical is None:
            vertical = [.5] * len(horizontal)
        for h, z in zip(horizontal, vertical):
            for _ in range(10):
                self.time_ns += 100_000_000
                for axis, value in enumerate((h, h, z)):
                    self.position[axis] += value / 100
                self.result = self.estimator.process(self.sample(), self.state)
        return self.result


class CandidateQualityTests(unittest.TestCase):
    def setUp(self):
        directory = TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.path = Path(directory.name) / "baseline.json"

    def estimator(self, **settings):
        return Estimator("quality-test", self.path, startup_delay_s=0., **settings)

    def assert_vector(self, actual, expected):
        for value, target in zip(actual, expected):
            self.assertAlmostEqual(value, target)

    def test_five_stable_blocks_pass_and_clear_rejection(self):
        replay = Replay(self.estimator())
        first = replay.blocks([.5] * 4, [.25] * 4)
        self.assertEqual(first.accepted_blocks, 4)
        self.assertFalse(self.path.exists())
        result = replay.blocks([.5], [.25])
        self.assert_vector(result.baseline_cm, (.5, .5, .25))
        self.assertEqual(result.baseline_source, "pending")
        self.assertFalse(result.baseline_held)
        self.assertEqual(result.candidate_rejection, "")
        self.assertEqual(result.candidate_rejections, 0)

    def test_bad_quality_on_either_axis_rejects_then_retries(self):
        cases = {
            "dispersion": [.2, .3, .5, .8, .9],
            "rise": [.5, .5, .5, .9, .9],
            "absolute": [3.] * 5,
        }
        for direction in ("horizontal", "vertical"):
            for reason, values in cases.items():
                with self.subTest(direction=direction, reason=reason):
                    self.path = self.path.with_name(direction + reason + ".json")
                    replay = Replay(self.estimator())
                    horizontal = values if direction == "horizontal" else [.5] * 5
                    vertical = values if direction == "vertical" else [.5] * 5
                    result = replay.blocks(horizontal, vertical)
                    self.assertEqual(result.candidate_rejection, reason + "_" + direction)
                    self.assertEqual(result.candidate_rejections, 1)
                    self.assertEqual(result.accepted_blocks, 4)
                    self.assertEqual(result.baseline_source, "default")
                    self.assertFalse(self.path.exists())
                    result = replay.blocks([.5] * 5)
                    self.assertEqual(result.baseline_source, "pending")
                    self.assertEqual(result.candidate_rejection, "")
                    self.assertGreaterEqual(result.candidate_rejections, 1)
                    self.assert_vector(result.baseline_cm, (.5, .5, .5))

    def test_rejected_candidate_cannot_extend_training_deadline(self):
        replay = Replay(self.estimator(training_s=6.))
        replay.blocks([3.] * 5)
        result = replay.blocks([.5] * 8)
        self.assertEqual(result.candidate_rejections, 2)
        self.assertEqual(result.baseline_source, "default")
        self.assertFalse(self.path.exists())

    def test_prior_ratio_rejection_retries_and_smooths_only_accepted_values(self):
        first = Replay(self.estimator())
        first.blocks([.5] * 5)
        first.estimator.update_flight(replace(first.state, armed=False, landed=True))
        second = Replay(self.estimator(), "flight-two")
        rejected = second.blocks([1.5] * 5, [1.5] * 5)
        self.assertEqual(rejected.candidate_rejection, "prior_ratio")
        self.assertEqual(rejected.candidate_rejections, 1)
        self.assertNotIn("pending", json.loads(self.path.read_text()))
        accepted = second.blocks([.6] * 5, [.6] * 5)
        self.assertEqual(accepted.candidate_rejection, "")
        self.assertEqual(accepted.baseline_source, "confirmed")
        self.assert_vector(accepted.baseline_cm, (.5, .5, .5))
        self.assert_vector(json.loads(self.path.read_text())["pending"]["rms_cm"], (.52, .52, .52))

    def test_quality_checks_happen_before_prior_smoothing(self):
        first = Replay(self.estimator())
        first.blocks([1.5] * 5, [1.5] * 5)
        first.estimator.update_flight(replace(first.state, armed=False, landed=True))
        second = Replay(self.estimator(), "flight-two")
        result = second.blocks([2.5] * 5)
        self.assertEqual(result.candidate_rejection, "absolute_horizontal")
        self.assertNotIn("pending", json.loads(self.path.read_text()))

    def test_quality_policy_and_thresholds_are_part_of_persistence_binding(self):
        replay = Replay(self.estimator())
        replay.blocks([.5] * 5)
        content = json.loads(self.path.read_text())
        self.assertEqual(content["binding"]["candidate_quality"],
                         {"version": 1, "max_relative_mad": .35,
                          "max_rise_ratio": 1.5, "max_rms_cm": 2.})
        changed = Replay(self.estimator(candidate_max_relative_mad=.2))
        self.assertEqual(changed.result.baseline_source, "default")
        content["binding"].pop("candidate_quality")
        content["binding"]["version"] = 1
        self.path.write_text(json.dumps(content))
        legacy = Replay(self.estimator())
        self.assertEqual(legacy.result.baseline_source, "default")

    def test_quality_threshold_validation(self):
        cases = {
            "candidate_max_relative_mad": [-.1, float("nan"), float("inf"), True, "0.3"],
            "candidate_max_rise_ratio": [.99, float("nan"), float("inf"), False, None],
            "candidate_max_rms_cm": [0., .01, float("nan"), float("inf"), True],
        }
        for name, values in cases.items():
            for value in values:
                with self.subTest(name=name, value=value), self.assertRaises(ValueError):
                    self.estimator(**{name: value})

    def test_fault_keeps_active_reference_but_retracts_disk_candidate(self):
        replay = Replay(self.estimator())
        replay.blocks([.5] * 5)
        replay.state = replace(replay.state, healthy=False)
        result = replay.blocks([.5])
        self.assertEqual(result.baseline_source, "held")
        self.assertTrue(result.baseline_held)
        self.assert_vector(result.baseline_cm, (.5, .5, .5))
        self.assert_vector(result.ratio, (1., 1., 1.))
        self.assertNotIn("pending", json.loads(self.path.read_text()))
        restarted = Replay(self.estimator())
        self.assertEqual(restarted.result.baseline_source, "default")
        replay.state = replace(replay.state, healthy=True)
        result = replay.blocks([.5] * 6)
        self.assertTrue(result.baseline_held)
        self.assertNotIn("pending", json.loads(self.path.read_text()))
        replay.state = replace(replay.state, flight_id="flight-two")
        result = replay.blocks([.5])
        self.assertFalse(result.baseline_held)
        self.assertEqual(result.baseline_source, "default")
        self.assert_vector(result.baseline_cm, (1., 1., 1.))

    def test_each_stream_discontinuity_holds_reference_and_stops_learning(self):
        for fault in ("invalid_sample", "duplicate_time", "sample_gap", "time_reversal", "frame_changed"):
            with self.subTest(fault=fault):
                self.path = self.path.with_name(fault + ".json")
                replay = Replay(self.estimator())
                replay.blocks([.5] * 5)
                point = replay.sample()
                if fault == "invalid_sample":
                    point = replace(point, orientation_xyzw=(0., 0., 0., 0.))
                elif fault == "sample_gap":
                    replay.time_ns += 200_000_000
                    point = replay.sample()
                elif fault == "time_reversal":
                    replay.time_ns -= 100_000_000
                    point = replay.sample()
                elif fault == "frame_changed":
                    replay.frame = "map-changed"
                    point = replay.sample()
                result = replay.estimator.process(point, replay.state)
                self.assertEqual(result.state, fault)
                self.assertIsNone(result.ratio)
                self.assertTrue(result.baseline_held)
                self.assertEqual(result.baseline_source, "held")
                self.assert_vector(result.baseline_cm, (.5, .5, .5))
                self.assertNotIn("pending", json.loads(self.path.read_text()))
                result = replay.blocks([.5] * 6)
                self.assertTrue(result.baseline_held)
                self.assert_vector(result.baseline_cm, (.5, .5, .5))
                self.assert_vector(result.ratio, (1., 1., 1.))
                self.assertNotIn("pending", json.loads(self.path.read_text()))

    def test_gap_before_candidate_completion_prevents_later_calibration(self):
        replay = Replay(self.estimator())
        replay.blocks([.5] * 4)
        replay.time_ns += 200_000_000
        result = replay.estimator.process(replay.sample(), replay.state)
        self.assertEqual(result.state, "sample_gap")
        result = replay.blocks([.5] * 6)
        self.assertEqual(result.accepted_blocks, 0)
        self.assertEqual(result.baseline_source, "held")
        self.assertFalse(self.path.exists())

    def test_restart_with_unhealthy_first_sample_retracts_loaded_candidate(self):
        replay = Replay(self.estimator())
        replay.blocks([.5] * 5)
        restarted = self.estimator()
        result = restarted.process(replay.sample(), replace(replay.state, healthy=False))
        self.assertTrue(result.baseline_held)
        self.assert_vector(result.baseline_cm, (.5, .5, .5))
        self.assertNotIn("pending", json.loads(self.path.read_text()))

    def test_restart_unhealthy_restores_confirmed_denominator_before_holding(self):
        replay = Replay(self.estimator())
        replay.blocks([.3] * 5, [.3] * 5)
        replay.estimator.update_flight(replace(replay.state, armed=False, landed=True))
        restarted = self.estimator()
        state = replace(replay.state, flight_id="flight-two", healthy=False)
        result = restarted.process(replay.sample(), state)
        self.assertTrue(result.baseline_held)
        self.assertEqual(result.baseline_source, "held")
        self.assert_vector(result.baseline_cm, (.3, .3, .3))
        self.assertIn("confirmed", json.loads(self.path.read_text()))

    def test_airborne_disarm_retracts_pending_and_holds_until_new_flight(self):
        replay = Replay(self.estimator())
        replay.blocks([.5] * 5)
        replay.state = replace(replay.state, armed=False, landed=False)
        result = replay.blocks([.5])
        self.assertTrue(result.baseline_held)
        self.assertEqual(result.baseline_source, "held")
        self.assert_vector(result.baseline_cm, (.5, .5, .5))
        self.assertNotIn("pending", json.loads(self.path.read_text()))
        replay.state = replace(replay.state, armed=True)
        result = replay.blocks([.5] * 6)
        self.assertTrue(result.baseline_held)
        self.assertNotIn("pending", json.loads(self.path.read_text()))
        replay.state = replace(replay.state, armed=False, landed=True)
        replay.estimator.update_flight(replay.state)
        self.assertNotIn("confirmed", json.loads(self.path.read_text()))
        replay.state = replace(replay.state, flight_id="flight-two", armed=True, landed=False)
        result = replay.blocks([.5])
        self.assertFalse(result.baseline_held)
        self.assertEqual(result.baseline_source, "default")

    def test_new_flight_clears_held_even_without_learning_or_storage(self):
        replay = Replay(self.estimator(learn_baseline=False))
        replay.estimator.reset()
        result = replay.blocks([.5])
        self.assertTrue(result.baseline_held)
        replay.state = replace(replay.state, flight_id="flight-two")
        result = replay.blocks([.5])
        self.assertFalse(result.baseline_held)
        self.assertEqual(result.baseline_source, "default")


if __name__ == "__main__":
    unittest.main()
