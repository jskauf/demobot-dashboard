"""Offline grid bridge tests. No ROS imports, hardware or HTTP connections."""
import ast
from array import array
from base64 import b64decode, b64encode
from concurrent.futures import Future
import math
from pathlib import Path
from types import SimpleNamespace as NS
import time
import unittest
from unittest.mock import Mock
import zlib

from correction_clock import CorrectionClock
from map_demand import MapDemand, frontier_ahead


def grid(values=(-1, 0, 100, -1), x=0., sec=5):
    origin = NS(position=NS(x=x, y=-1.), orientation=NS(x=0., y=0., z=0., w=1.))
    return NS(data=array('b', values), header=NS(stamp=NS(sec=sec, nanosec=0)),
              info=NS(width=2, height=2, resolution=.009999999776, origin=origin))


def bridge(post):
    # Load only the actual bridge methods, independent of the ROS image.
    src = Path(__file__).with_name('mapping_ros.py')
    tree = ast.parse(src.read_text())
    cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == 'DemoBotMapping')
    cls.bases = []
    cls.body = [n for n in cls.body if n.name != '__init__']
    tree.body = [n for n in tree.body if n is cls or
                 isinstance(n, ast.FunctionDef) and n.name in ('get_yaw', 'stamp_ms')]
    env = dict(post_mapping=post, time=time, zlib=zlib, b64encode=b64encode, math=math,
               CorrectionClock=CorrectionClock, frontier_ahead=frontier_ahead,
               Time=Mock(), TransformException=RuntimeError)
    exec(compile(tree, str(src), 'exec'), env)
    b = env['DemoBotMapping']()
    b.server_ticket = 7
    b.grid_epoch = b.grids_received = b.grids_delivered = b.grid_peak_ms = b.loaded_after_ms = 0
    b.graph_op = b.bulk_future = b.reset_done = b.reset_future = None
    b.trail_decoder = Mock()
    b.grid_window = time.monotonic()
    b.invalidate_graph_cache()
    b.io = Mock()
    b.io.submit.side_effect = lambda *args: Future()
    return b


class GridDelivery(unittest.TestCase):
    def setUp(self):
        self.post = Mock(return_value={'accepted': True})
        self.b = bridge(self.post)

    def complete(self):
        b = self.b
        work, *args = b.io.submit.call_args.args
        b.bulk_future.set_result(work(*args))
        b.deliver_bulk()

    def test_grid_subscription_tracks_frontier_and_stop(self):
        b = self.b
        b.map_demand = MapDemand()
        b.grid_subscription = object()
        b.destroy_subscription = Mock(return_value=True)
        b.subscribe_grid = Mock(return_value=object())
        b.buffer = Mock()
        pose = NS(translation=NS(x=.3,y=0),rotation=NS(x=0.,y=0.,z=0.,w=1.))
        b.buffer.lookup_transform.return_value.transform = pose
        b.gyro = None
        b.grid_wheels = dict(armed=True,online=True,rpm=[12,12])

        def check(want):
            b.grid_bridge_ok = time.monotonic()
            b.grid_wheels['rpm_mono_ms'] = b.grid_bridge_ok*1000
            b.check_map_demand()
            self.assertEqual(b.grid_subscription is not None, want)

        first = grid(values=[0]*80000)
        first.info.width, first.info.height = 400, 200
        b.receive_map(first)
        check(True)  # first upload still pending
        self.complete()
        b.map_demand.refresh = True
        check(False)
        self.assertIs(b.latest_map,first)
        b.map_demand.next_probe = 0
        pose.translation.x = 3
        check(True)
        # Do not lose the request until a replacement grid is acknowledged.
        b.receive_map(first)
        check(True)
        self.complete()
        check(False)
        b.grid_wheels.update(armed=False,rpm=[0,0])
        check(True)

    def test_async_coalescing_and_lossless_signed_grid(self):
        b = self.b
        a, c = grid(), grid(x=.2)
        b.receive_map(a)
        b.receive_map(grid(x=.1))
        b.receive_map(c)
        self.assertEqual(b.io.submit.call_count, 1)
        self.post.assert_not_called()
        self.complete()
        tile = self.post.call_args.args[1]['map']
        self.assertEqual(zlib.decompress(b64decode(tile['cells'])), a.data.tobytes())
        self.assertEqual(tile['resolution'], .01)
        self.assertIs(b.pending_map, c)
        self.complete()
        self.assertEqual(self.post.call_args.args[1]['map']['origin'], [.2, -1., 0.])
        self.assertEqual((b.grids_received, b.grids_delivered), (3, 2))
        self.assertIsNone(b.pending_map)

    def test_duplicate_keeps_trail_and_cell_changes(self):
        b = self.b
        b.receive_map(grid())
        self.complete()
        b.receive_map(grid(sec=6))
        self.complete()
        self.assertEqual(self.post.call_count, 1)
        b.trajectory_pending, b.trajectory = True, [[1., 2.]]
        b.receive_map(grid(sec=7))
        self.complete()
        data = self.post.call_args.args[1]
        self.assertNotIn('map', data)
        self.assertEqual(data['trajectory'], b.trajectory)
        b.receive_map(grid(values=(0, 0, 100, -1)))
        self.complete()
        self.assertIn('map', self.post.call_args.args[1])
        self.assertEqual(b.grids_delivered, 2)

    def test_rejection_retries_before_signature_commits(self):
        self.post.side_effect = [{'accepted': False}, {'accepted': True}]
        b = self.b
        b.receive_map(grid())
        self.complete()
        self.assertIsNone(b.map_signature)
        self.complete()
        self.assertEqual(self.post.call_count, 2)
        self.assertIsNotNone(b.map_signature)

    def test_stale_completion_after_load(self):
        b = self.b
        b.receive_map(grid())
        b.invalidate_graph_cache()
        b.graph_op = {'action': 'load'}
        b.receive_map(grid())
        b.graph_op = None
        b.loaded_after_ms = 5000
        b.receive_map(grid())
        self.complete()
        self.assertIsNone(b.map_signature)
        self.assertIsNone(b.pending_map)
        b.receive_map(grid(sec=6))
        self.complete()
        self.assertEqual(self.post.call_count, 2)
        self.assertEqual(b.grids_delivered, 1)

    def test_reset_and_ticket_change(self):
        b = self.b
        b.reset_future = Future()
        b.receive_map(grid())
        b.io.submit.assert_not_called()
        b.reset_future = None
        b.deliver_bulk()
        b.server_ticket += 1
        self.complete()
        self.assertIsNone(b.map_signature)
        self.complete()
        self.assertEqual(self.post.call_args.args[1]['ticket'], b.server_ticket)
        self.assertEqual(b.grids_delivered, 1)


if __name__ == '__main__':
    unittest.main()
