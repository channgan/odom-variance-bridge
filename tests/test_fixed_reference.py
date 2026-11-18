"""Fixed-reference mode never learns or reads/writes calibration history."""
from dataclasses import replace
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

from odom_variance_bridge.core import Estimator, FlightState, Sample


STATE = FlightState("flight-one", True, False, True, True)
FIXED_CM = (1., 1., 1.)


def sample(tick, *, frame="map"):
    seconds = tick * .02
    return Sample(1_000_000_000 + tick * 20_000_000,
                  (.05 * seconds,) * 3, (0., 0., 0., 1.), (0., 0., 0.), frame, "body")


def stream(estimator, start=0, stop=401, state=STATE):
    return [estimator.process(sample(tick), state) for tick in range(start, stop)]


class FixedReferenceTests(unittest.TestCase):
    def setUp(self):
        directory = TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.path = Path(directory.name) / "baseline.json"

    def fixed(self):
        return Estimator("fixed-test", self.path, startup_delay_s=0., learn_baseline=False)

    def assert_fixed(self, results):
        for result in results:
            self.assertEqual(result.baseline_cm, FIXED_CM)
            self.assertEqual(result.accepted_blocks, 0)
            self.assertEqual(result.candidate_rejections, 0)

    def test_compatible_pending_file_is_ignored_and_never_modified(self):
        # Make genuine compatible history, so ignoring it cannot be explained
        # by a malformed file or a mismatched profile/window policy.
        learning = Estimator("fixed-test", self.path, startup_delay_s=0.)
        learned = stream(learning)
        self.assertEqual(learned[-1].baseline_source, "pending")
        original = self.path.read_bytes()
        fixed = self.fixed()
        with patch.object(fixed, "_load_file", side_effect=AssertionError("must not read history")), \
                patch.object(fixed, "_save", side_effect=AssertionError("must not write history")):
            results = stream(fixed)
            self.assert_fixed(results)
            for ratio in results[-1].ratio:
                self.assertAlmostEqual(ratio, .5)
            fixed.update_flight(replace(STATE, armed=False, landed=True))
            next_flight = replace(STATE, flight_id="flight-two")
            self.assert_fixed(stream(fixed, 401, 802, next_flight))
        self.assertEqual(self.path.read_bytes(), original)

    def test_faults_reset_frame_change_and_new_flight_keep_one_cm(self):
        self.path.write_text("existing calibration file must stay untouched", encoding="utf-8")
        original = self.path.read_bytes()
        fixed = self.fixed()
        with patch.object(fixed, "_load_file", side_effect=AssertionError("must not read history")), \
                patch.object(fixed, "_save", side_effect=AssertionError("must not write history")):
            self.assert_fixed(stream(fixed))
            faults = [
                replace(sample(401), orientation_xyzw=(0., 0., 0., 0.)),
                sample(402), sample(402),  # Duplicate timestamp.
                sample(450), sample(440),  # Gap and clock reversal.
                sample(451, frame="map-changed"),
            ]
            self.assert_fixed([fixed.process(point, STATE) for point in faults])
            fixed.reset()
            fixed.update_flight(None)
            self.assert_fixed(stream(fixed, 452, 853))
            self.assert_fixed(stream(fixed, 853, 854, replace(STATE, healthy=False)))
            self.assert_fixed(stream(fixed, 854, 855, replace(STATE, armed=False, landed=False)))
            state = replace(STATE, flight_id="flight-two")
            results = stream(fixed, 855, 1256, state)
            self.assert_fixed(results)
            self.assertFalse(results[-1].baseline_held)
            self.assertEqual(results[-1].baseline_source, "default")
        self.assertEqual(self.path.read_bytes(), original)

    def test_stable_flights_do_not_create_history(self):
        fixed = self.fixed()
        self.assert_fixed(stream(fixed))
        fixed.reset()
        fixed.update_flight(replace(STATE, armed=False, landed=True))
        self.assert_fixed(stream(fixed, 401, 802, replace(STATE, flight_id="flight-two")))
        self.assertFalse(self.path.exists())


if __name__ == "__main__":
    unittest.main()
