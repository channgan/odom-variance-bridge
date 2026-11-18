"""ROS adapter integration checks with real Noetic messages and captured transport."""
import copy
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

try:
    import rospy
    from nav_msgs.msg import Odometry
    from std_msgs.msg import String, Empty
    from odom_variance_bridge import node as adapter
    ROS_AVAILABLE = True
except ImportError:
    ROS_AVAILABLE = False


class Publisher:
    def __init__(self):
        self.messages = []

    def publish(self, message):
        self.messages.append(copy.deepcopy(message))


@unittest.skipUnless(ROS_AVAILABLE, 'requires ROS 1 Noetic messages')
class AdapterTests(unittest.TestCase):
    def setUp(self):
        self.temp = TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.now = 100.
        for target, kwargs in (
            ('time.monotonic', {'side_effect': lambda: self.now}),
            ('rospy.Time.now', {'return_value': rospy.Time(123)}),
            ('rospy.get_name', {'return_value': '/test'}),
        ):
            p = patch(target, **kwargs)
            p.start()
            self.addCleanup(p.stop)

    def node(self, *, legacy=True, **settings):
        parameters = {'~profile': 'test', '~state_path': str(Path(self.temp.name)/'state.json'),
                      '~min_std_m': .01, '~normal_std_m': .1, '~max_std_m': .2,
                      '~full_scale_ratio': 3., '~apply_covariance': True,
                      '~inflate_only': False, '~startup_delay_s': 0.,
                      **({'~variance_model': 'learned_ratio', '~quality_covariance_guard': True} if legacy else {}),
                      **{'~'+k: v for k, v in settings.items()}}
        with patch.object(rospy, 'get_param', side_effect=lambda k, v: parameters.get(k, v)), \
             patch.object(rospy, 'resolve_name', side_effect=lambda name: '/'+name), \
             patch.object(rospy, 'Publisher', side_effect=lambda *a, **k: Publisher()), \
             patch.object(rospy, 'Subscriber'), patch.object(rospy, 'Timer'), patch.object(rospy, 'loginfo'):
            return adapter.OdometryVarianceBridge()

    def flight(self, node, **changes):
        state = dict(flight_id='one', armed=True, landed=False, stable=False, healthy=True)
        state.update(changes)
        node._on_flight(String(data=json.dumps(state)))

    def send(self, node, tick, motion=.05, variance=.0001, bad=False, heartbeat=True):
        self.now = 100+tick*.02
        if heartbeat:
            self.flight(node)
        msg = Odometry()
        ns = 1_000_000_000 + tick*20_000_000
        msg.header.stamp = rospy.Time(ns//1_000_000_000, ns%1_000_000_000)
        msg.header.frame_id, msg.child_frame_id = 'map', 'base'
        msg.pose.pose.orientation.w = 0. if bad else 1.
        msg.pose.pose.position.x = tick*.02*motion
        msg.pose.covariance = [variance if i%7 == 0 else 0. for i in range(36)]
        before = copy.deepcopy(msg)
        node.last_summary = None
        node._on_odom(msg)
        result = node.odom_pub.messages[-1]
        self.assertEqual(result.header, before.header)
        self.assertEqual(result.pose.pose, before.pose.pose)
        self.assertEqual(result.twist, before.twist)
        status = node.diag_pub.messages[-1].status[0]
        values = {x.key: json.loads(x.value) for x in status.values}
        return result, status, values

    def stream(self, node, start=0, stop=100, **kw):
        for tick in range(start, stop):
            output = self.send(node, tick, **kw)
        return output

    def test_default_is_fixed_reference_without_covariance_guard(self):
        node = self.node(legacy=False)
        self.assertEqual(node.variance_model, 'fixed_ratio')
        self.assertFalse(node.estimator._learn_baseline)
        self.assertFalse(node.quality_covariance_guard)
        output, _, values = self.stream(node)
        self.assertEqual(values['baseline_source'], 'fixed')
        self.assertEqual(values['baseline_rms_cm_xyz'], [1., 1., 1.])
        self.assertAlmostEqual(output.pose.covariance[0], .055**2)
        self.assertFalse(Path(node.state_path).exists())

    def test_fixed_alarm_is_diagnostic_only_without_global_floor(self):
        node = self.node(legacy=False)
        output, status, values = self.stream(node, motion=.35)
        self.assertEqual(status.level, 2)
        self.assertEqual(values['quality_level'], 'error')
        self.assertAlmostEqual(output.pose.covariance[0], .2**2)
        self.assertAlmostEqual(output.pose.covariance[14], .01**2)
        self.assertFalse(values['quality_covariance_guard'])

    def test_fixed_reset_warmup_and_unhealthy_keep_incoming_covariance(self):
        node = self.node(legacy=False)
        self.stream(node)
        node._on_reset(Empty())
        output, status, values = self.send(node, 100, variance=.0036)
        self.assertEqual(status.level, 2)
        self.assertFalse(values['covariance_applied'])
        self.assertIsNone(values['guarded_position_std_cm_xyz'])
        self.assertAlmostEqual(output.pose.covariance[0], .0036)
        # Once a complete RMS exists, an old diagnostic latch does not raise
        # the mapping above its fixed-reference value.
        output, _, values = self.stream(node, 101, 165)
        self.assertEqual(values['quality_level'], 'degraded')
        self.assertTrue(values['covariance_applied'])
        self.assertAlmostEqual(output.pose.covariance[0], .055**2)
        self.flight(node, healthy=False)
        output, _, values = self.send(node, 165, variance=.0036, heartbeat=False)
        self.assertFalse(values['covariance_applied'])
        self.assertAlmostEqual(output.pose.covariance[0], .0036)

    def test_fixed_covariance_error_does_not_enable_guard(self):
        node = self.node(legacy=False)
        self.stream(node)
        output, status, values = self.send(node, 100, variance=-1.)
        self.assertEqual(status.level, 2)
        self.assertFalse(values['covariance_applied'])
        self.assertIsNone(values['guarded_position_std_cm_xyz'])
        self.assertEqual(output.pose.covariance[0], -1.)

    def test_normal_mapping_and_shadow(self):
        node = self.node()
        output, status, values = self.stream(node)
        self.assertEqual(status.level, 0)
        self.assertAlmostEqual(output.pose.covariance[0], .055**2)
        self.assertEqual(values['quality_level'], 'ok')
        shadow = self.node(apply_covariance=False)
        output, _, values = self.stream(shadow)
        self.assertFalse(values['covariance_applied'])
        self.assertEqual(output.pose.covariance[0], .0001)

    def test_warning_and_critical_floor_preserve_larger_input(self):
        node = self.node()
        output, status, values = self.stream(node, motion=.25)
        self.assertEqual(values['quality_level'], 'warning')
        self.assertEqual(status.level, 1)
        self.assertAlmostEqual(output.pose.covariance[14], .1**2)
        node = self.node()
        output, status, values = self.stream(node, motion=.35, variance=.09)
        self.assertEqual(values['quality_level'], 'error')
        self.assertEqual(status.level, 2)
        self.assertEqual(output.pose.covariance[0], .09)
        self.assertTrue(values['covariance_applied'])

    def test_reset_warmup_uses_floor_then_recovers(self):
        node = self.node()
        self.stream(node)
        node._on_reset(Empty())
        output, status, values = self.send(node, 100)
        self.assertEqual(status.level, 2)
        self.assertIsNone(values['residual_rms_cm_xyz'])
        self.assertAlmostEqual(output.pose.covariance[0], .2**2)
        output, status, values = self.stream(node, 101, 270)
        self.assertEqual(values['quality_level'], 'ok')
        self.assertTrue(values['baseline_held'])
        self.assertAlmostEqual(output.pose.covariance[0], .055**2)

    def test_unknown_unhealthy_and_airborne_disarm_stay_guarded(self):
        node = self.node()
        self.stream(node)
        self.flight(node, healthy=False)
        output, _, values = self.send(node, 100, heartbeat=False)
        self.assertEqual(values['quality_level'], 'degraded')
        self.assertAlmostEqual(output.pose.covariance[0], .2**2)
        self.flight(node, armed=False, landed=False)
        for tick in range(101, 240):
            self.now = 100+tick*.02
            self.flight(node, armed=False, landed=False)
            output, _, values = self.send(node, tick, heartbeat=False)
        self.assertEqual(values['quality_level'], 'degraded')
        node._on_flight(String(data='bad'))
        output, _, values = self.send(node, 240, heartbeat=False)
        self.assertEqual(values['quality_level'], 'degraded')
        self.assertAlmostEqual(output.pose.covariance[0], .2**2)

    def test_expired_state_and_odometry_watchdog(self):
        node = self.node()
        self.stream(node)
        self.now += .3
        with patch.object(node.estimator, 'reset', wraps=node.estimator.reset) as reset:
            node._watchdog(None)
            self.now += .1
            node._watchdog(None)
            self.assertEqual(reset.call_count, 1)
        self.assertEqual(node.quality_decision.level, 'degraded')
        self.assertTrue(node.estimator._bad_flight)
        self.assertEqual(node.estimator._baseline_source, 'held')
        self.assertEqual(node.diag_pub.messages[-1].status[0].level, 2)
        node.flight_seen -= 2
        node._watchdog(None)
        self.assertIsNone(node.flight)
        output, _, values = self.send(node, 115, heartbeat=False)
        self.assertAlmostEqual(output.pose.covariance[0], .2**2)

    def test_invalid_sample_gap_and_duplicate_are_errors(self):
        for tick, bad in ((100, True), (115, False), (99, False)):
            with self.subTest(tick=tick, bad=bad):
                node = self.node()
                self.stream(node)
                output, status, values = self.send(node, tick, bad=bad)
                self.assertEqual(status.level, 2)
                self.assertEqual(values['quality_level'], 'degraded')
                self.assertAlmostEqual(output.pose.covariance[0], .2**2)

    def test_reception_gap_between_watchdog_ticks_invalidates_learning(self):
        node = self.node()
        self.stream(node)
        node.odom_seen -= .3  # Measurement stamps remain consecutive.
        output, status, values = self.send(node, 100)
        self.assertTrue(node.estimator._bad_flight)
        self.assertTrue(values['baseline_held'])
        self.assertEqual(status.level, 2)
        self.assertAlmostEqual(output.pose.covariance[0], .2**2)

    def test_invalid_covariance_reported_without_fabricating_matrix(self):
        node = self.node()
        self.stream(node)
        output, status, values = self.send(node, 100, variance=-1.)
        self.assertFalse(values['covariance_applied'])
        self.assertEqual(output.pose.covariance[0], -1.)
        self.assertEqual(status.level, 2)

    def test_landing_and_new_flight_clear_alarm(self):
        node = self.node()
        self.stream(node, motion=.35)
        self.flight(node, landed=True, armed=False)
        output, _, values = self.send(node, 100, heartbeat=False)
        self.assertFalse(values['covariance_applied'])
        self.assertEqual(output.pose.covariance[0], .0001)
        self.flight(node, flight_id='two')
        output, _, values = self.send(node, 101, heartbeat=False)
        self.assertEqual(values['quality_level'], 'warming')
        self.assertFalse(values['baseline_held'])

    def test_unknown_startup_does_not_invent_flight_state(self):
        node = self.node()
        output, _, values = self.stream(node, heartbeat=False)
        self.assertFalse(values['covariance_applied'])
        self.assertEqual(output.pose.covariance[0], .0001)


if __name__ == '__main__':
    unittest.main()
