import math
import unittest
import numpy as np
from odom_consistency import PositionConsistency


class SharedKernelTest(unittest.TestCase):
    def test_residual_limit(self):
        for axes, expected in [([.5, -.5, .5], False), ([0, -.501, 0], True),
                               ([0, 0, .501], True)]:
            kernel = PositionConsistency()
            zero = [0, 0, 0]
            warmup = kernel.update_world(1, 0, zero, zero)
            self.assertFalse(warmup.exceeds_residual_limit())
            result = kernel.update_world(100000001, 0, axes, zero)
            self.assertEqual(result.exceeds_residual_limit(), expected)
            self.assertEqual(kernel.residual_stamp_ns, 100000001)
            self.assertTrue(result.exceeds_residual_limit(49))
            with self.assertRaises(ValueError):
                result.exceeds_residual_limit(float("nan"))

    def test_body_rotation_warmup_and_reset(self):
        world = PositionConsistency()
        body = PositionConsistency()
        for i in range(111):
            t = 1_000_000_000 + i * 10_000_000
            pos = [0, i * .011, 0]
            a = world.update_world(t, 0, pos, [0, 1, 0])
            b = body.update_body(t, 0, pos, [math.sqrt(.5), 0, 0, math.sqrt(.5)], [1, 0, 0])
            for field in ("residual_cm", "residual_rms_cm", "position_variance_m2"):
                x, y = getattr(a, field), getattr(b, field)
                if x is None:
                    self.assertIsNone(y)
                else:
                    np.testing.assert_allclose(x, y, atol=1e-12)
            self.assertEqual(a.residual_cm is None, i < 10)
            self.assertEqual(a.residual_rms_cm is None, i < 100)
        np.testing.assert_allclose(a.residual_cm, [0, 1, 0], atol=1e-12)
        np.testing.assert_allclose(a.position_variance_m2, [.0001, .01, .0001])
        self.assertIsNone(world.update_world(t+10_000_000, 1, pos, [0, 0, 0]).residual_cm)


if __name__ == "__main__":
    unittest.main()
