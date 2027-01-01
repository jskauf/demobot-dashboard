"""Background monitoring tests. No dashboard startup, ROS or hardware calls."""
from dataclasses import replace
import json
import math
from pathlib import Path
import sys
import threading
import time
import unittest
from unittest.mock import Mock, patch

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'dashboard'))
from drift_review import Candidate, DriftReview, Frame, GlobalVotes, fresh_frame, project
from live_position import LivePosition
from map_matching import prepare_map
from wall_check import wall_check


def packet(stamp, seq=1):
    received = round(stamp * 1000)
    return ({'id': 21}, dict(pose=[0., 0., 0.], odom_pose=[0., 0., 0.],
                            pose_stamp_ms=received, map_odom_stamp_ms=received + 300,
                            odom_stamp_ms=received, pose_received_ms=received, wheels_online=True),
            dict(stamp=stamp, id=seq, points=[[d, 1., 42] for d in range(360)]),
            dict(footprint=[], lidar=dict(x=0., y=0., yaw_deg=0., wheel_masks_deg=[])))


def sample(stamp, seq):
    _, m, scan, layout = packet(stamp, seq)
    layout['footprint'] = [[.1, .1], [.1, -.1], [-.1, -.1], [-.1, .1]]
    return fresh_frame(m, scan, layout, stamp + .1)


def grid():
    return dict(free=np.ones((501, 501), bool), distance=np.full((501, 501), .5, np.float32),
                origin=[-2.5, -2.5, 0.], res=.01)


class Detector(unittest.TestCase):
    def setUp(self):
        self.d = DriftReview()
        self.grid = grid()

    def test_duplicate_and_out_of_order(self):
        first = sample(100., 100)
        self.d.observe(self.grid, first)
        self.assertIsNone(self.d.observe(self.grid, sample(100.1, 100)))
        self.assertIsNone(self.d.observe(self.grid, sample(100., 101)))
        self.assertIsNone(self.d.observe(self.grid, sample(99.9, 99)))
        self.assertIsNone(self.d.observe(self.grid, sample(100.2, 98)))
        self.assertFalse(self.d.drift)

    def test_latch_and_clear(self):
        for i in range(4):
            r = self.d.observe(self.grid, sample(100. + .2*i, i+1))
            self.assertEqual(r['drift'], i == 3)
        token = self.d.epoch
        self.grid['free'].fill(False)
        r = self.d.observe(self.grid, sample(101., 5))
        self.assertEqual(r['state'], 'unknown')
        self.assertTrue(r['drift'])
        self.assertIsNot(token, self.d.epoch)
        self.grid['distance'].fill(.01)
        for i in range(6):
            r = self.d.observe(self.grid, sample(101.2 + .2*i, 6+i))
            self.assertEqual(r['drift'], i < 5)
        json.dumps(r, allow_nan=False)

    def test_stale_measurements(self):
        _, m, scan, geo = packet(100.)
        self.assertIsNone(fresh_frame(m, scan, geo, 100.5))
        self.assertIsNone(fresh_frame(m, scan, geo, 99.8))
        for key in ['pose_stamp_ms', 'odom_stamp_ms', 'map_odom_stamp_ms', 'pose_received_ms']:
            self.assertIsNone(fresh_frame(dict(m, **{key: 97000}), scan, geo, 100.1))
        self.assertIsNone(fresh_frame(dict(m, wheels_online=False), scan, geo, 100.1))

    def test_gap_and_jump_cancel_pending_solution(self):
        for change in [None, sample(103., 5), replace(sample(101., 5), odom=[1., 0., 0.])]:
            self.d = DriftReview()
            for i in range(4):
                self.d.observe(self.grid, sample(100. + .2*i, i+1))
            token = self.d.epoch
            self.d.candidate = Candidate([1., 0., 0.], [0., 0., 0.], 100., 100.5, 3)
            r = self.d.observe(self.grid, change)
            self.assertIsNot(token, self.d.epoch)
            self.assertIsNone(self.d.candidate)
            self.assertFalse(r['confirmed'])

    def test_foreground_requires_stable_background_and_independent_visible_walls(self):
        # A temporary nearer arc replaces 100 of 172 previously visible rays.
        # The other 72 still match in three independent directions.
        yy, xx = np.indices(self.grid['free'].shape)
        self.grid['distance'] = np.abs(np.hypot(yy-250, xx-250)*.01 - 2.)
        def sweep(index, close=False, turn=False, sparse=False):
            frame = sample(100.+index*.1, index)
            angles = list(range(100)) + [a+i for a in (130, 210, 300) for i in range(24)]
            if sparse:
                angles = angles[:-24]
            points = [[a, .7 if a<100 and close else 2., 48] for a in angles]
            return replace(frame, scan={**frame.scan, 'points': points},
                           odom=[0., 0., .1 if turn else 0.])
        for i in (1,2):
            self.assertEqual(self.d.observe(self.grid, sweep(i))['state'], 'agree')
        for i in range(3,9):
            f = sweep(i, close=True)
            self.assertEqual(wall_check(self.grid, f.scan, f.geometry, f.pose)['state'], 'disagree')
            result = self.d.observe(self.grid, f)
            self.assertFalse(result['drift'])
            self.assertEqual(result['state'], 'uncertain')
            self.assertEqual(result['visible_state'], 'agree')
            self.assertEqual(result['raw_state'], 'disagree')
            self.assertEqual(result['occluded'], 100)
            self.assertEqual(self.d.good, 0)
        self.assertEqual(self.d.observe(self.grid, sweep(9))['state'], 'agree')
        for flags in [dict(sparse=True), dict(turn=True)]:
            d = DriftReview()
            for i in (1,2):
                d.observe(self.grid, sweep(i))
            for i in range(3,8):
                result = d.observe(self.grid, sweep(i, close=True, **flags))
            self.assertTrue(result['drift'])
        # Permanent change must eventually be treated as conflicting evidence.
        for i in range(10,34):
            result = self.d.observe(self.grid, sweep(i, close=True))
        self.assertTrue(result['drift'])

    def test_single_direction_does_not_warn(self):
        f = sample(100., 1)
        partial = dict(f.scan, points=[[i/2, 1., 1] for i in range(80)])
        r = wall_check(self.grid, partial, f.geometry, f.pose)
        self.assertGreaterEqual(r['known'], 60)
        self.assertEqual(r['state'], 'unknown')

    def test_partial_correction_preserves_votes_and_requires_all_six_new_scans(self):
        for i in range(4):
            self.d.observe(self.grid, sample(100. + .1*i, i+1))
        self.assertTrue(self.d.searching())
        epoch = self.d.epoch
        votes = GlobalVotes()
        def walls(grid, scan, geometry, pose):
            if pose[0] == 0:
                return dict(state='uncertain', known=109, sectors=5, support=.31, median=.13)
            return dict(state='agree')
        def match(grid, scan, geometry, **kw):
            return dict(status='matched', rays=109, score=.81, margin=.17, pose=[.25, 0., 0.])
        with patch('drift_review.wall_check', side_effect=walls), patch('drift_review.match_scan', side_effect=match):
            for i in range(9):
                frame = sample(100.4 + .1*i, i+5)
                result = self.d.observe(self.grid, frame)
                self.assertEqual(result['state'], 'uncertain')
                self.assertEqual(result['confirmed'], i == 8)
                if i < 8:
                    self.assertIs(self.d.epoch, epoch)
                    self.assertEqual(self.d.searching(), i < 3)
                    if self.d.searching():
                        self.d.candidate = votes.add(self.grid, frame)
        self.assertEqual(result['proposal'], [.25, 0., 0.])
        self.assertEqual(result['heldout'], .81)

    def test_uncertain_alone_never_latches_and_sparse_or_improving_views_break_votes(self):
        weak = dict(state='uncertain', known=109, sectors=5, support=.31, median=.13)
        with patch('drift_review.wall_check', side_effect=lambda *a: dict(weak)):
            for i in range(12):
                self.assertFalse(self.d.observe(self.grid, sample(100. + .1*i, i+1))['drift'])
                self.assertFalse(self.d.searching())
        for fields in [dict(known=59), dict(sectors=2), dict(support=.45), dict(median=.12),
                       dict(state='unknown'), dict(state='agree')]:
            with self.subTest(fields=fields):
                d = DriftReview()
                for i in range(4):
                    d.observe(self.grid, sample(100. + .1*i, i+1))
                self.assertTrue(d.searching())
                d.candidate = Candidate([1., 0., 0.], [0., 0., 0.], 100., 100.3, 4)
                with patch('drift_review.wall_check', return_value={**weak, **fields}):
                    d.observe(self.grid, sample(100.4, 5))
                self.assertFalse(d.searching())
                self.assertIsNone(d.candidate)

    def test_drift_latch_does_not_preserve_stale_votes(self):
        for i in range(4):
            self.d.observe(self.grid, sample(100. + .1*i, i+1))
        self.assertTrue(self.d.searching())
        self.grid['distance'].fill(.13)
        for i in range(5):
            self.d.observe(self.grid, sample(102. + .1*i, i+5))
            self.assertEqual(self.d.searching(), i >= 3)

    def test_ambiguous_and_inconsistent_votes(self):
        votes = GlobalVotes()
        with patch('drift_review.match_scan') as fit, patch('drift_review.wall_check', return_value={'state': 'agree'}):
            fit.return_value = dict(status='matched', rays=120, margin=.13, pose=[1., 0., 0.])
            self.assertIsNone(votes.add(self.grid, sample(100., 1)))
            self.assertIsNone(votes.add(self.grid, sample(100.2, 1)))
            self.assertEqual(len(votes.votes), 1)
            fit.return_value = dict(status='matched', rays=120, margin=.13, pose=[2., 0., 0.])
            self.assertIsNone(votes.add(self.grid, sample(100.4, 3)))
            self.assertEqual(len(votes.votes), 1)
            fit.return_value = dict(status='ambiguous', pose=None)
            self.assertIsNone(votes.add(self.grid, sample(100.6, 4)))
            self.assertEqual(len(votes.votes), 0)

    def test_projection_wraps_heading(self):
        x, y, h = project([0, 0, math.pi - .1], [0, 0, 0], [1, 0, .2])
        self.assertAlmostEqual(h, -math.pi + .1)
        self.assertAlmostEqual(x, -math.cos(.1))
        self.assertAlmostEqual(y, math.sin(.1))


class Workers(unittest.TestCase):
    def test_context_switch_during_load(self):
        contexts = iter([('a', 'floor', 1), ('b', 'floor', 1)])
        report = Mock()
        m = LivePosition(lambda: next(contexts), Mock(), Mock(), report)
        m.stop = threading.Event()
        with patch('live_position.prepare_map', return_value=grid()):
            m._sample()
        report.assert_not_called()
        self.assertIsNone(m.grid)

    def test_slow_solver_does_not_block_sampling_or_publish_after_reset(self):
        current = [('a', 'floor', 1)]
        stop, solving, release, switched = [threading.Event() for _ in range(4)]
        reports = []
        def snapshot():
            tick = time.time()
            tile, m, scan, geo = packet(tick, len(reports) + 1)
            geo['footprint'] = [[.1, .1], [.1, -.1], [-.1, -.1], [-.1, .1]]
            return tile, m, scan, geo
        def report(key, decision):
            reports.append((key, decision))
            if key[-1] == 2:
                switched.set()
        def solve(reference, frame):
            solving.set()
            release.wait(2.)
            return Candidate([1., 0., 0.], [0., 0., 0.], frame.stamp, frame.stamp, frame.scan['id'])
        monitor = LivePosition(lambda: current[0], snapshot, Mock(), report)
        monitor.PERIOD = .10
        with patch('live_position.prepare_map', side_effect=lambda _: grid()), patch.object(GlobalVotes, 'add', side_effect=solve):
            monitor.start(stop)
            try:
                self.assertTrue(solving.wait(2.))
                current[0] = ('a', 'floor', 2)
                self.assertTrue(switched.wait(1.))
                release.set()
                time.sleep(.14)
                self.assertIsNone(monitor.review.candidate)
                self.assertTrue(all(not d['confirmed'] for _, d in reports))
                self.assertTrue(any(k[-1] == 2 and not d['drift'] for k, d in reports))
            finally:
                release.set()
                stop.set()
                for thread in monitor.threads:
                    thread.join(2.)
                    self.assertFalse(thread.is_alive())


PATH = ROOT / 'run3/path'
@unittest.skipUnless((PATH / 'graph_analysis/old/preview.json').is_file()
                     and (PATH / 'confirm-1798187278078.json').is_file(), 'Recorded drive not staged')
class RecordedTurn(unittest.TestCase):
    def test_three_fits_then_six_new_frames_with_measured_motion(self):
        g = prepare_map(json.loads((PATH / 'graph_analysis/old/preview.json').read_text()))
        geo = json.loads((PATH / 'layout.json').read_text())
        rows = json.loads((PATH / 'confirm-1798187278078.json').read_text())
        detector, votes = DriftReview(), GlobalVotes()
        first = None
        for i, (t, scan, packet, _) in enumerate(rows):
            f = fresh_frame(packet, scan, geo, t/1000)
            result = detector.observe(g, f)
            json.dumps(result, allow_nan=False)
            if result['confirmed']:
                self.assertIsNotNone(first)
                self.assertEqual(i - first, 6)
                self.assertGreater(result['shift'], 1.1)
                self.assertLess(result['shift'], 1.26)
                self.assertEqual(result['odom'], packet['odom_pose'])
                self.assertEqual(result['stamp'], scan['stamp'])
                self.assertEqual(result['scan_id'], scan['id'])
                self.assertGreaterEqual(result['heldout'], .60)
                break
            if detector.searching():
                detector.candidate = votes.add(g, f)
                if detector.candidate:
                    first = i
        else:
            self.fail('No confirmed turn estimate')


if __name__ == '__main__':
    unittest.main()
