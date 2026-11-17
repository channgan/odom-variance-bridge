"""Absolute-MSE units, interpolation, and streaming integration contracts."""
import math
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from odom_variance_bridge.consistency_table import position_variances_m2, variances_from_rms_cm
from odom_variance_bridge.core import Estimator, FlightState, Sample, pose_covariance


class AbsoluteCalibrationTests(unittest.TestCase):
    def test_floor_and_independent_axis_caps(self):
        self.assertEqual(position_variances_m2(0, 0), (.0004, .0004, .0004))
        self.assertEqual(position_variances_m2(1e100, 0), (.04, .04, .0004))
        self.assertEqual(position_variances_m2(0, 1e100), (.0004, .0004, .04))
        self.assertEqual(position_variances_m2(1e100, 1e100), (.04, .04, .04))

    def test_measured_reference_and_linear_variance(self):
        h1, h2 = 3.8659454713259107, 4.824298517903341
        v1, v2 = .00042810914898529185, .0005205619618587471
        self.assertAlmostEqual(position_variances_m2((h1+h2)/2, 0)[0], (v1+v2)/2, places=14)
        ref = position_variances_m2(5.821061564055943, 5.487761222634772)
        self.assertAlmostEqual(ref[0], .0005244999109788966, places=14)
        self.assertEqual(ref[2], .0004)
        self.assertAlmostEqual(100*math.sqrt(ref[0]), 2.2901963037672046)

    def test_extrapolation_is_continuous_and_uses_absolute_mse(self):
        h,_,z = position_variances_m2(10,10)
        self.assertAlmostEqual(100*math.sqrt(h), 2.9429117204, places=5)
        self.assertAlmostEqual(100*math.sqrt(z), 3.0871722873, places=5)
        for axis,cap in ((0,433.2064878),(2,306.5463752)):
            before=position_variances_m2(cap-.01,cap-.01)[axis]
            after=position_variances_m2(cap+.01,cap+.01)[axis]
            self.assertLess(before,.04)
            self.assertEqual(after,.04)

    def test_rms_units_and_invalid_values(self):
        raw=(.3,.4,.2)
        expected=position_variances_m2(math.hypot(3,4)/math.sqrt(2),2)
        self.assertEqual(variances_from_rms_cm(raw),expected)
        for value in (-1,math.nan,math.inf):
            with self.assertRaises(ValueError):
                position_variances_m2(value,0)
            with self.assertRaises(ValueError):
                position_variances_m2(0,value)

    def test_stream_raw_rms_survives_cache_and_breaks_on_gap(self):
        with TemporaryDirectory() as directory:
            path=Path(directory)/'state.json'
            path.write_text('old learned calibration', encoding='utf8')
            estimator=Estimator('absolute',path,learn_baseline=False)
            flight=FlightState('one',True,False,True,True)
            results=[]
            for i in range(81):
                t=i*.02
                sample=Sample(round(t*1e9),(t*.1,t*.2,t*.03),(0,0,0,1),(0,0,0),'map','body')
                results.append(estimator.process(sample,flight))
            for actual,expected in zip(results[-1].residual_rms_cm,(1,2,.3)):
                self.assertAlmostEqual(actual,expected)
            self.assertEqual(results[50].residual_rms_cm,results[51].residual_rms_cm)
            covariance=[0.]*36
            for i in range(6):
                covariance[7*i]=1.
            target=variances_from_rms_cm(results[-1].residual_rms_cm)
            result=pose_covariance(covariance,target,inflate_only=False)
            self.assertEqual(tuple(result[7*i] for i in range(3)),target)
            self.assertEqual(tuple(result[7*i] for i in range(3,6)),(1.,1.,1.))
            broken=estimator.process(Sample(3_000_000_000,(0,0,0),(0,0,0,1),(0,0,0),'map','body'),flight)
            self.assertIsNone(broken.residual_rms_cm)
            self.assertEqual(path.read_text(encoding='utf8'),'old learned calibration')
