"""Exercise local odometry with a real TF buffer, without spinning any ROS nodes."""
import time
import unittest
from unittest.mock import Mock, patch
from pathlib import Path

try:
    import rclpy
except ModuleNotFoundError:
    rclpy = None


@unittest.skipUnless(rclpy, 'Run inside the mapping image')
class LocalTransformTest(unittest.TestCase):
    def setUp(self):
        # No network access, publishers, drive service, or real credentials.
        original = Path.read_text
        with patch.object(Path, 'read_text', lambda p: 'test' if p.name == 'ros-token' else original(p)):
            import mapping_ros as bridge
        self.b = bridge
        self.node = Mock(buffer=bridge.Buffer(), gyro=None, x=1., y=2., heading=0.,
                         travel=bridge.TravelModel(),
                         clock_time=time.monotonic(), last_speed=time.monotonic(),
                         linear_speed=0., turn_speed=0.)

    def write_odom(self, ms):
        n, b = self.node, self.b
        n.get_clock().now().to_msg.return_value = b.Time(nanoseconds=ms*1000000).to_msg()
        b.DemoBotMapping.update_odometry(n)
        self.assertEqual(b.stamp_ms(n.tf.sendTransform.call_args.args[0].header.stamp), ms)
        self.assertEqual(b.stamp_ms(n.odom.publish.call_args.args[0].header.stamp), ms)

    def correction(self, ms):
        b = self.b
        t = b.TransformStamped()
        t.header.frame_id, t.child_frame_id = 'map', 'odom'
        t.header.stamp = b.Time(nanoseconds=ms*1000000).to_msg()
        t.transform.rotation.w = 1.
        t.transform.translation.x = 3.
        self.node.buffer.set_transform(t, 'slam')

    def test_current_odom_without_a_tf_echo(self):
        b = self.b
        self.correction(1000)
        self.correction(1900)
        self.write_odom(1100)
        self.node.x = 1.2
        self.write_odom(1520)
        result = self.node.buffer.lookup_transform('map', 'base_link', b.Time())
        self.assertEqual(b.stamp_ms(result.header.stamp), 1520)
        self.assertAlmostEqual(result.transform.translation.x, 4.2)

    def test_missing_or_old_slam_is_not_refreshed_by_odometry(self):
        b = self.b
        self.write_odom(1100)
        with self.assertRaises(b.TransformException):
            self.node.buffer.lookup_transform('map', 'base_link', b.Time())
        self.correction(1100)
        self.correction(1200)
        self.write_odom(1800)
        result = self.node.buffer.lookup_transform('map', 'base_link', b.Time())
        self.assertEqual(b.stamp_ms(result.header.stamp), 1200)

    def test_wheel_metadata_belongs_to_integration_and_expires_on_source_time(self):
        n = self.node
        n.wheel_stamp_ms, n.wheel_sample_id = 910, 40
        self.write_odom(1000)
        n.wheel_stamp_ms, n.wheel_sample_id = 1020, 41
        self.assertEqual(n.odom_wheels, (910, 40))
        self.write_odom(1025)
        self.assertEqual(n.odom_wheels, (1020, 41))
        n.last_speed = time.monotonic() - .71
        n.linear_speed, n.turn_speed = .3, .4
        self.write_odom(1800)
        self.assertEqual(n.odom_wheels, (None, None))
        self.assertEqual((n.linear_speed,n.turn_speed), (0.,0.))

    def test_expired_gyro_falls_back_to_wheel_rate(self):
        n = self.node
        n.gyro = dict(epoch=1, stamp=time.monotonic()-.2, rate=8., yaw=0.)
        n.turn_speed = .2
        self.write_odom(1000)
        self.assertEqual(n.odom.publish.call_args.args[0].twist.twist.angular.z, .2)


    def test_trail_reset_skips_inflight_results_and_coalesces_updates(self):
        from concurrent.futures import Future
        worker = Mock()
        first, last = Future(), Future()
        worker.submit.side_effect = [first, last]
        with patch.object(self.b, 'ProcessPoolExecutor', return_value=worker):
            q = self.b.TrailDecoder()
        q.push(b'old', 0)
        self.assertIsNone(q.poll())
        q.clear()
        q.push(b'superseded', 100)
        q.push(b'newest', 100)
        self.assertIsNone(q.poll())
        self.assertEqual(worker.submit.call_count, 1)
        first.set_result([[8, 8]])
        self.assertIsNone(q.poll())
        worker.submit.assert_called_with(self.b.decode_trajectory, b'newest', 100)
        last.set_result([[1, 2]])
        self.assertEqual(q.poll(), [[1, 2]])
        q.close()

    def test_trail_respects_map_load_cutoff_and_order(self):
        from rclpy.serialization import serialize_message
        b = self.b
        array = b.MarkerArray()
        for i in [3, 1, 2]:
            marker = b.Marker()
            marker.id, marker.ns = i, 'slam_toolbox'
            marker.header.stamp = b.Time(seconds=2).to_msg()
            marker.pose.position.x = float(i)
            array.markers.append(marker)
        raw = serialize_message(array)
        self.assertIsNone(b.decode_trajectory(raw, 2000))
        self.assertEqual(b.decode_trajectory(raw, 1999), [[1.,0.],[2.,0.],[3.,0.]])


if __name__ == '__main__':
    unittest.main()
