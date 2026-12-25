"""Regression checks for stationary map alignment and the one-turn fallback."""
import math
from pathlib import Path
import tempfile
import threading
import time
import unittest
from unittest.mock import Mock, patch

from map_alignment import align_grids, confirm_alignment
from map_library import MapLibrary, NeedsSeed, SweepUnmatched, nearby
import test_map_matching as fixtures


class GridTest(unittest.TestCase):
    def setUp(self):
        self.world = fixtures.SavedMapMatchTest()
        self.world.setUp()
        self.world.res = .05
        self.world.local = [2.5, 2.4, .4]
        self.saved = self.world.grid(False)
        self.expected = self.world.expected()
        self.world.origin = [4, -3, -1.7]
        self.live = self.world.grid(False)
        self.pose = self.world.expected()

    def align(self, saved):
        return align_grids(saved, self.live, self.pose, time.monotonic()+10)

    def test_translated_rotated_frames(self):
        self.assertTrue(nearby(self.expected, self.align(self.saved), .03, .03))

    def test_repeated_rooms(self):
        with self.assertRaisesRegex(NeedsSeed, 'Multiple positions'):
            self.align(self.world.grid(True))

    def test_sparse_and_expired(self):
        with self.assertRaisesRegex(NeedsSeed, 'timed out'):
            align_grids(self.saved, self.live, self.pose, 0)
        self.live['distance'][:, :95] = 1.
        with self.assertRaisesRegex(NeedsSeed, 'Too little'):
            self.align(self.saved)

    def test_angle_wrap_and_independent_confirmation(self):
        proposals = [dict(status='matched', pose=[1., 2., math.pi-.01*(-1)**i]) for i in range(6)]
        checks = [dict(status='matched', score=.7)]*6
        with patch('map_matching.match_scan', side_effect=proposals+checks) as match:
            result = confirm_alignment(None, [1., 2., math.pi], lambda: ({}, {}))
            self.assertTrue(nearby(result, [1., 2., math.pi], .001, .001))
            self.assertEqual(match.call_count, 12)
            self.assertTrue(all(c.kwargs.get('verify') for c in match.call_args_list[6:]))
        with patch('map_matching.match_scan', side_effect=proposals+checks[:5]+[dict(status='ambiguous')]):
            with self.assertRaisesRegex(NeedsSeed, 'could not confirm'):
                confirm_alignment(None, [1., 2., math.pi], lambda: ({}, {}))


class FlowTest(unittest.TestCase):
    def setUp(self):
        root = tempfile.TemporaryDirectory()
        self.addCleanup(root.cleanup)
        self.lib = MapLibrary(Path(root.name), threading.RLock(), Mock(), Mock(return_value=''), Mock())
        self.lib.sweep = Mock()
        self.lib.localize = Mock(side_effect=NeedsSeed('ambiguous'))
        self.complete = SweepUnmatched('weak panorama', [0, 0, 0], time.monotonic()-1)
        self.lib.sweep.run.side_effect = self.complete

    def test_complete_turn_falls_back_once_without_a_second_turn(self):
        self.lib.localize_grid = Mock(return_value=([4, 1, 0], None))
        self.assertEqual(self.lib.find_position('floor', None, True), ([4, 1, 0], None))
        self.lib.sweep.run.assert_called_once()
        self.lib.localize_grid.assert_called_once_with('floor', None, self.complete)

    def test_cancel_and_block_do_not_retry(self):
        self.lib.localize_grid = Mock()
        for reason in ('cancelled', 'obstacle', 'turn stalled', 'incomplete'):
            self.lib.sweep.run.side_effect = NeedsSeed(reason)
            with self.assertRaisesRegex(NeedsSeed, reason):
                self.lib.find_position('floor', None, True)
        self.lib.localize_grid.assert_not_called()

    def test_loaded_or_recovery_graph_never_proves_its_own_pose(self):
        self.lib.localize_grid = Mock()
        self.lib.active_id = 'floor'
        with self.assertRaises(SweepUnmatched):
            self.lib.find_position('floor', None, True)
        self.lib.active_id = None
        self.lib.recovery.touch()
        with self.assertRaises(SweepUnmatched):
            self.lib.find_position('floor', None, True)
        self.lib.localize_grid.assert_not_called()

    def test_boot_and_manual_seed_never_trigger_motion(self):
        self.lib.snapshot.return_value = ({}, dict(wheels_online=True), {}, {})
        self.lib.localize_grid = Mock(return_value=([4, 1, 0], None))
        self.assertEqual(self.lib.find_position('floor', None, False), ([4, 1, 0], None))
        with self.assertRaises(NeedsSeed):
            self.lib.find_position('floor', [1, 2, 3], False)
        self.lib.localize_grid.assert_called_once()
        self.lib.sweep.run.assert_not_called()

    def test_changed_odometry_and_repeated_frames_abort(self):
        now = time.time()
        stamps = dict.fromkeys(('pose_stamp_ms', 'pose_received_ms', 'odom_stamp_ms', 'map_odom_stamp_ms'), now*1000)
        packet = dict(stamps, pose=[0, 0, 0], odom_pose=[.2, 0, 0], wheels_online=True)
        scan = dict(stamp=now, id=1)
        self.lib.fresh_scan = Mock(return_value=({'id':3}, packet, scan, {}))
        with self.assertRaisesRegex(NeedsSeed, 'Position changed'):
            self.lib.localize_grid({}, None, self.complete)
        packet['odom_pose'] = [0, 0, 0]
        with patch('map_matching.prepare_map'), patch('map_alignment.align_grids',return_value=[0,0,0]):
            with self.assertRaisesRegex(NeedsSeed, 'Repeated'):
                self.lib.localize_grid({}, None, self.complete)
        self.lib.instance = 'new'
        with self.assertRaisesRegex(NeedsSeed, 'expired'):
            self.lib.localize_grid({}, 'old', self.complete)


class OcclusionTest(unittest.TestCase):
    def setUp(self):
        world = fixtures.SavedMapMatchTest()
        world.setUp()
        world.res = .05
        world.local = [2.5, 2.4, .4]
        # Make the distant layout asymmetric even when the nearby columns vanish.
        world.red[12:25,60:68] = 40
        world.red[75:88,22:32] = 40
        world.red[80:98,80:98] = 40
        self.saved = world.grid(False)
        self.expected = world.expected()
        self.geo = world.geometry
        self.scan = world.raycast()
        for i, point in enumerate(self.scan['points']):
            if i % 4 < 2:
                point[1] = .6
        # The live occupancy grid includes an obstacle missing from the saved one.
        world.red[47:54,61:63] = 40
        world.origin = [4., -3., -1.7]
        self.live = world.grid(False)
        self.pose = world.expected()

    def test_clutter_never_moves_the_whole_map_solution(self):
        from map_alignment import confirm_walls
        from map_matching import match_scan
        self.assertNotEqual(match_scan(self.saved, self.scan, self.geo, self.expected)['status'], 'matched')
        original = [list(r) for r in self.scan['points']]
        frame = Mock(return_value=(self.scan, self.geo))
        result = confirm_walls(self.saved, self.live, self.pose, self.expected, frame,
                               time.monotonic()+10, 'ros', [0,0,0])
        self.assertEqual(result.pose, self.expected)
        self.assertEqual(frame.call_count, 12)
        self.assertEqual(self.scan['points'], original)
        self.assertEqual(result.instance, 'ros')

    def test_conflicting_distant_position_and_same_grid_rejected(self):
        from map_alignment import confirm_walls
        bad = self.expected.copy()
        bad[0] += .3
        frame = Mock()
        for live in (self.live, self.saved):
            with self.assertRaises(NeedsSeed):
                confirm_walls(self.saved, live, self.pose, bad, frame, time.monotonic()+10, 'ros', [0,0,0])
        frame.assert_not_called()

    def test_sparse_single_direction_or_all_near_rejected(self):
        from map_alignment import wall_scan
        for pts in ([], self.scan['points'][:12],
                    [[a,.7,q] for a,r,q in self.scan['points']],
                    [r for r in self.scan['points'] if r[0]<45]):
            with self.assertRaises(NeedsSeed):
                wall_scan(self.saved, {'points':pts}, self.geo, self.expected)

    def test_fresh_transform_and_wheel_checks_after_load(self):
        from map_alignment import WallMatch, wall_points
        points = wall_points(self.live, self.pose)
        evidence = WallMatch(self.expected, 'ros', [0,0,0], time.monotonic(), points)
        calls = []
        def frame(after):
            stamp = after+100
            calls.append(after)
            packet = dict(pose=self.expected, odom_pose=[0,0,0], wheels_online=True, odom_stamp_ms=stamp,
                          pose_stamp_ms=stamp, pose_received_ms=stamp, map_odom_stamp_ms=stamp)
            return {'id':4}, packet, dict(self.scan,id=len(calls),stamp=stamp/1000), self.geo
        lib = Mock(instance='ros')
        lib.fresh_scan.side_effect = frame
        MapLibrary.verify_walls(lib, self.saved, evidence, 1000, True)
        self.assertEqual(calls, [1000,1100,1200,1300,1400,1500])
        evidence.odometry[0] = .1
        with self.assertRaisesRegex(NeedsSeed, 'moved'):
            MapLibrary.verify_walls(lib, self.saved, evidence, 1000, True)
        lib.instance = 'new'
        with self.assertRaisesRegex(NeedsSeed, 'expired'):
            MapLibrary.verify_walls(lib, self.saved, evidence, 1000, True)


class ParkedSweepTest(unittest.TestCase):
    def test_handoff_bound_to_map_boot_time_and_single_use(self):
        import json
        with tempfile.TemporaryDirectory() as folder:
            lib = MapLibrary(folder, None, None, None, None)
            lib.selected_id = lib.operation['id'] = 'd'*32
            path = Path(folder)/'parked-sweep.json'
            data = dict(id=lib.selected_id, boot='a', stamp=time.time(), pose=[1.,2.,3.])
            original = Path.read_text
            def read(ref):
                if ref == Path('/proc/sys/kernel/random/boot_id'):
                    return 'a'
                return original(ref)
            with patch.object(Path, 'read_text', read):
                for override in [dict(id='b'*32), dict(boot='b'), dict(stamp=time.time()-601), dict(stamp=time.time()+30), dict(pose=None), {}]:
                    path.write_text(json.dumps(dict(data, **override)))
                    self.assertEqual(lib.take_parked_sweep(), None if override else data)
                    self.assertIsNone(lib.take_parked_sweep())
