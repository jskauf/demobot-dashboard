"""Regressions for choosing a viewing angle without accepting a pose."""
import math
import time
import unittest
from unittest.mock import patch

import numpy as np

from map_library import NeedsSeed, nearby
from map_search import choose_view
import test_map_matching as fixtures


class ViewTest(unittest.TestCase):
    def setUp(self):
        self.views = [(i*math.pi/4, {'id': i}) for i in range(9)]
        self.start = [1., 2., -3.]
        self.deadline = time.monotonic()+10

    def test_raycast_against_asymmetric_room(self):
        world = fixtures.SavedMapMatchTest()
        world.setUp()
        world.res = .06
        world.local = [3., 3., .4]
        # Recesses and columns at different bearings distinguish the far walls.
        for a, b, c, d in [(12,25,60,68), (75,88,22,32), (80,98,80,98),
                           (15,73,16,20), (38,55,88,98), (12,21,27,42), (88,98,44,50)]:
            world.red[a:b, c:d] = 40
        views = []
        for yaw, _ in self.views:
            world.local[2] = .4+yaw
            views.append((yaw, world.raycast()))
        delta, prediction = choose_view(world.grid(False), views, world.geometry, self.deadline)
        self.assertTrue(0 < abs(delta) <= math.pi/2)
        self.assertTrue(nearby(prediction, world.expected(), .06, .03))

    def select(self, eligible, *, distant=None, walls=True):
        cloud = {'turn_points': np.array([[1., 0.], [2.1, 0.]])}
        def match(_, scan, geometry, seed=None, verify=False):
            i = scan['id']
            self.assertIn(i, (1, 2, 6, 7))
            if verify and not scan.get('filtered'):
                return {'status': 'insufficient', 'score': 0., 'rays': 0}
            pose = [1., 2., -3.+self.views[i][0]]
            if verify:
                self.assertTrue(nearby(seed, pose, .001, .001))
                self.assertTrue(-math.pi <= seed[2] <= math.pi)
                return dict(status='matched', score=.86)
            self.assertIsNone(seed)
            if i not in eligible:
                return {'status': 'ambiguous'}
            return dict(status='matched', score=eligible[i], pose=pose, margin=.12)

        def filtered(_, scan, geometry, pose, *, require_clutter):
            self.assertTrue(require_clutter)
            return dict(scan, filtered=True)
        with patch('map_search.turn_cloud', return_value=cloud), \
                patch('map_search.align_grids', side_effect=[self.start, distant or self.start]), \
                patch('map_search.check_wall_pose', return_value=walls), \
                patch('map_search.wall_scan', side_effect=filtered), \
                patch('map_search.match_scan', side_effect=match):
            return choose_view({}, self.views, {}, self.deadline)

    def test_best_observed_view_and_origin_heading(self):
        angle, predicted = self.select({1:.65, 7:.81, 6:.76})
        self.assertAlmostEqual(angle, -math.pi/4)
        self.assertEqual(predicted, self.start)

    def test_small_overshoot_is_clamped(self):
        self.views[2] = (math.pi/2+.01, self.views[2][1])
        self.assertEqual(self.select({2:.85})[0], math.pi/2)

    def test_ambiguous_view_disagreeing_geometry_and_timeout_fail_closed(self):
        with self.assertRaises(NeedsSeed):
            self.select({})
        with self.assertRaises(NeedsSeed):
            self.select({7:.95}, distant=[1.2, 2., -3.])
        with self.assertRaises(NeedsSeed):
            self.select({7:.95}, walls=False)
        with self.assertRaises(NeedsSeed):
            choose_view({}, self.views[:-1], {}, self.deadline)
        with self.assertRaises(NeedsSeed):
            choose_view({}, self.views, {}, 0.)
