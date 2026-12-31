"""Graph display tests. No ROS graph, live services or hardware are used."""
import ast
from concurrent.futures import Future
import math
from pathlib import Path
import struct
from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock, patch


def bridge():
    src = Path(__file__).with_name('mapping_ros.py')
    tree = ast.parse(src.read_text())
    keep = {'stamp_ms', '_trail_headers', '_same_trail', 'decode_trajectory',
            '_trail_priority', 'TrailDecoder', 'update_dashboard'}
    tree.body = [n for n in ast.walk(tree)
                 if isinstance(n, (ast.ClassDef, ast.FunctionDef)) and n.name in keep]
    env = dict(math=math, struct=struct, time=Mock(), multiprocessing=Mock(), os=Mock(),
               ProcessPoolExecutor=Mock(), Marker=NS(ADD=0), MarkerArray=object(),
               deserialize_message=Mock(), _trail_cache=None, TransformException=LookupError,
               Time=Mock(), post_mapping=Mock())
    exec(compile(tree, str(src), 'exec'), env)
    env['time'].monotonic.return_value = env['time'].time.return_value = 1.
    return NS(**env)


def graph(sec=1, mid=2., count=3):
    # Representative CDR1 marker headers with compact stand-in pose bodies.
    raw = bytearray(b'\x00\x01\x00\x00' + struct.pack('<I', count))
    markers = []
    for i in range(1, count + 1):
        position = NS(x=mid if i == 2 else float(i), y=0.)
        header = NS(frame_id='map', stamp=NS(sec=sec, nanosec=i))
        m = NS(header=header, ns='slam_toolbox', id=i, type=2, action=0, pose=NS(position=position))
        markers.append(m)
        raw.extend(struct.pack('<iI', sec, i))
        for name in (header.frame_id, m.ns):
            raw.extend(struct.pack('<I', len(name) + 1) + name.encode() + b'\0')
            raw.extend(b'\x7e' * (-len(raw) % 4))
        raw.extend(struct.pack('<iiidd', m.id, m.type, m.action, position.x, position.y))
    return bytes(raw), NS(markers=markers)


class DisplayTests(unittest.TestCase):
    def setUp(self):
        self.b = bridge()
        self.q = self.b.TrailDecoder()
        self.worker = self.q.worker

    def decode(self, sec=1, cutoff=0, **kwargs):
        raw, msg = graph(sec, **kwargs)
        self.b.deserialize_message.return_value = msg
        return self.b.decode_trajectory(raw, cutoff)

    def test_restamped_graph_skips_deserialization_but_checks_new_load_boundary(self):
        points = self.decode()
        self.assertEqual(points, [[1., 0.], [2., 0.], [3., 0.]])
        self.assertEqual(self.decode(sec=2), points)
        self.assertIsNone(self.decode(sec=3, cutoff=3000))
        self.assertEqual(self.decode(sec=4, cutoff=3000), points)
        self.b.deserialize_message.assert_called_once()

    def test_loop_closure_same_length_same_endpoints_and_new_vertices(self):
        self.decode()
        self.assertEqual(self.decode(sec=2, mid=2.5)[1][0], 2.5)
        self.assertEqual(self.decode(sec=3, mid=2.5, count=4)[-1][0], 4.)
        self.assertEqual(self.b.deserialize_message.call_count, 3)

    def test_unknown_encoding_or_mismatched_headers_always_use_native_decoder(self):
        raw, msg = graph()
        self.b.deserialize_message.return_value = msg
        for packet in (b'\x00\x07' + raw[2:], raw.replace(b'slam_toolbox', b'SLAM_TOOLBOX')):
            for _ in range(2):
                self.assertEqual(self.b.decode_trajectory(packet, 0)[1][0], 2.)
        self.assertEqual(self.b.deserialize_message.call_count, 4)

    def test_seed_once_without_viewer_and_resume_from_latest(self):
        q = self.q
        self.worker.submit.side_effect = [Future(), Future()]
        q.viewer = False
        q.push(b'seed', 0)
        q.poll()
        q.future.set_result([[1., 2.]])
        self.assertEqual(q.poll(), [[1., 2.]])
        for tick in (2, 3, 4):
            self.b.time.monotonic.return_value = tick
            q.push(bytes([tick]), 0)
            self.assertIsNone(q.poll())
        self.worker.submit.assert_called_once()
        q.viewer = True
        q.poll()
        self.worker.submit.assert_called_with(self.b.decode_trajectory, bytes([4]), 0)

    def test_reset_while_worker_busy_discards_old_result_even_without_viewer(self):
        q = self.q
        old, new = Future(), Future()
        self.worker.submit.side_effect = [old, new]
        q.push(b'old', 0)
        q.poll()
        q.viewer = False
        q.clear()
        q.push(b'new', 10)
        self.assertIsNone(q.poll())
        old.set_result([[9., 9.]])
        self.assertIsNone(q.poll())
        self.worker.submit.assert_called_with(self.b.decode_trajectory, b'new', 10)
        new.set_result([[1., 2.]])
        self.assertEqual(q.poll(), [[1., 2.]])

    def test_dashboard_missing_viewer_field_preserves_original_behavior(self):
        from correction_clock import CorrectionClock
        node = Mock(trail_decoder=self.q, reset_future=None, reset_done=None, server_ticket=1,
                    correction_clock=CorrectionClock(),
                    graph_op=None, loaded_after_ms=0, last_speed=1.,
                    odom_wheels=(900, 9), wheel_stamp_ms=950, wheel_sample_id=10)
        node.buffer.lookup_transform.side_effect = LookupError
        for fields, expected in (({'trajectory_viewer': False}, False), ({}, True)):
            node.pose_future = Future()
            node.pose_future.set_result(dict(reset=0, ticket=1, **fields))
            self.b.update_dashboard(node)
            packet = node.io.submit.call_args.args[2]
            self.assertEqual((packet['wheel_stamp_ms'], packet['wheel_sample_id']), (900, 9))
            self.assertIs(self.q.viewer, expected)
        self.assertEqual(node.io.submit.call_count, 2)

    def test_real_marker_array_in_mapping_image(self):
        try:
            from rclpy.serialization import serialize_message
        except ModuleNotFoundError:
            self.skipTest('Run inside the ROS mapping image')
        original = Path.read_text
        with patch.object(Path, 'read_text', lambda p: 'test' if p.name == 'ros-token' else original(p)):
            import mapping_ros as ros
        markers = ros.MarkerArray()
        for i in range(3):
            marker = ros.Marker()
            marker.id, marker.ns = i, 'slam_toolbox'
            marker.header.frame_id = 'map'
            marker.header.stamp.sec = 1
            marker.pose.position.x = float(i)
            markers.markers.append(marker)
        with patch.object(ros, '_trail_cache', None), patch.object(
                ros, 'deserialize_message', wraps=ros.deserialize_message) as native:
            first = ros.decode_trajectory(serialize_message(markers), 0)
            for marker in markers.markers:
                marker.header.stamp.sec = 2
            self.assertEqual(ros.decode_trajectory(serialize_message(markers), 1000), first)
            native.assert_called_once()
            markers.markers[1].pose.position.x = 1.25
            self.assertEqual(ros.decode_trajectory(serialize_message(markers), 1000)[1][0], 1.25)
            self.assertEqual(native.call_count, 2)


if __name__ == '__main__':
    unittest.main()
