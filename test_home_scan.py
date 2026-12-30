"""Stationary, simulated views only. No motor service or ROS required."""
from collections import deque
import json
import math
from pathlib import Path
import threading
import unittest
from unittest.mock import Mock, patch

from home_scan import compare_home, parked_view
from route_service import RouteService

ROOT = Path(__file__).parent
GEOMETRY = json.loads((ROOT/'geometry.json').read_text())
ZERO = (0., 0., 0.)


def rows(t=10, actual=ZERO, estimate=ZERO, sides=True, wall=1.6, count=5):
    # Intersect beams from the real mount with three sides of a room.
    x, y, yaw = actual
    mount = GEOMETRY['lidar']
    x += mount['x']*math.cos(yaw)-mount['y']*math.sin(yaw)
    y += mount['y']*math.cos(yaw)+mount['x']*math.sin(yaw)
    points = []
    for i in range(-140, 141):
        angle = math.radians(i/2)+yaw
        distance = (wall-x)/math.cos(angle)
        if sides and angle != 0:
            distance = min(distance, ((.8 if angle > 0 else -1.1)-y)/math.sin(angle))
        points.append([(-i/2)%360, distance, 9])
    result = []
    for i in range(count):
        now = t+i*.1
        stamp = round(1000*now)
        result.append((7, dict(stamp=now, period=.1, slot_count=720, points=points),
                       dict(rpm_stamp_ms=stamp, online=True, rpm=[0, 0]),
                       dict(odom_stamp_ms=stamp, pose_stamp_ms=stamp, wheels_online=True,
                            pose=list(estimate), odom_pose=list(actual))))
    return result


def view(t=10, count=12, **kw):
    return parked_view(rows(t, count=count, **kw), 7, t+count*.1, GEOMETRY)


class ParkedViews(unittest.TestCase):
    def test_recorded_history_requires_fresh_stationary_data(self):
        def capture(data):
            return parked_view(data, 7, 10.5, GEOMETRY)
        self.assertIsNotNone(capture(rows()[-3:]))
        self.assertIsNone(capture(rows()[-2:]))
        self.assertIsNone(capture(rows(8)))
        self.assertIsNone(capture([rows()[-1]]*5))
        for column, change in [(1, dict(slot_count=None)), (1, dict(stamp=10.1)),
                               (2, dict(rpm=[1,0])), (2, dict(rpm_stamp_ms=500)),
                               (3, dict(wheels_online=False)), (3, dict(odom_pose=[0, .01, 0])),
                               (3, dict(odom_stamp_ms=500)), (3, dict(pose_stamp_ms=100))]:
            data = rows()
            data[2][column].update(change)
            self.assertIsNone(capture(data), change)
        data = rows()
        data[2] = (6, *data[2][1:])
        self.assertIsNone(capture(data))

    def test_dashboard_clears_history_even_for_motion_between_scans(self):
        with patch.dict('sys.modules', {'smbus2':Mock(), 'drive_stream':Mock()}):
            import dashboard as d
        with patch.multiple(d, samples={}, map_reset=dict(ticket=7, pending=False),
                            home_history=deque(maxlen=5), robot_geometry=GEOMETRY,
                            pose_history=deque(maxlen=16)), patch('time.time', return_value=10.5):
            for _, scan, drive, pose in rows():
                d.record('drive_status', drive)
                d.record('map_pose', pose)
                d.record('lidar', scan)
            self.assertEqual(len(d.home_view(None).scans), 5)
            self.assertIsNone(d.home_view(8))
            d.record('drive_status', dict(drive, rpm=[1,1]))
            d.record('drive_status', drive)
            self.assertIsNone(d.home_view(7))

    def test_scan_flags_miss_even_when_map_inside_radius(self):
        actual = (.057, .01, math.radians(3.8))
        estimated = (.042, .01, math.radians(3.4))
        check = compare_home(view(), view(20,actual=actual,estimate=estimated), 7, ZERO, estimated)
        self.assertEqual(check['state'], 'review', check)
        self.assertAlmostEqual(check['scanCm'], 5.79, delta=.35)
        self.assertAlmostEqual(check['scanDeg'], 3.8, delta=.25)

    def test_match_wraps_heading_at_pi(self):
        home = [1., 2., math.pi-.01]
        estimate = [.974, 2., -math.pi+.01]
        check = compare_home(view(estimate=home), view(20,actual=(.026,0,.02),estimate=estimate),
                             7, home, estimate)
        self.assertEqual(check['state'], 'agrees', check)
        self.assertAlmostEqual(check['scanCm'], 2.6, delta=.3)

    def test_moving_surface_does_not_disappear_in_a_pooled_cloud(self):
        data = rows(20, count=12)
        data[4:8] = rows(20, wall=3., count=12)[4:8]
        end = parked_view(data, 7, 21.2, GEOMETRY)
        self.assertEqual(compare_home(view(), end, 7, ZERO, ZERO)['state'], 'inconclusive')

    def test_independent_windows_required(self):
        check = compare_home(view(), view(20,count=5), 7, ZERO, ZERO)
        self.assertEqual(check['state'], 'inconclusive')
        for n in (6, 8, 9, 12):
            check = compare_home(view(), view(20,count=n), 7, ZERO, ZERO)
            self.assertEqual(check['state'], 'agrees')
            self.assertEqual(check['groups'], min(3, n//3))
            self.assertEqual(check['sweeps'], n)
            self.assertEqual(check['spreadCm'], 0.)

    def test_opposite_signed_offsets_do_not_confirm_same_radius(self):
        data = rows(20, actual=(.011, 0., 0.), count=8)
        # Keep wheel odometry stationary but shift the observed surfaces.
        for i, row in enumerate(rows(20, actual=(-.011, 0., 0.), count=8)):
            if i >= 4:
                data[i] = (7, row[1], *data[i][2:])
        end = parked_view(data, 7, 20.8, GEOMETRY)
        check = compare_home(view(), end, 7, ZERO, ZERO)
        self.assertEqual(check['state'], 'inconclusive')
        self.assertGreater(check['spreadCm'], 1.5)
        self.assertNotIn('scanCm', check)

    def test_a_review_cannot_be_averaged_away(self):
        data = rows(20, actual=(.01, 0., 0.), count=12)
        for i, row in enumerate(rows(20, actual=(.02, 0., 0.), count=12)):
            if i >= 8:
                data[i] = (7, row[1], *data[i][2:])
        end = parked_view(data, 7, 21.2, GEOMETRY)
        check = compare_home(view(), end, 7, ZERO, ZERO)
        self.assertEqual(check['state'], 'review')
        self.assertLess(check['differenceCm'], 1.5)

    def test_review_when_only_the_settled_map_is_outside(self):
        estimate = (.054, 0., 0.)
        end = view(20,actual=(.043,0.,0.),estimate=estimate)
        result = compare_home(view(), end, 7, ZERO, estimate)
        self.assertLess(result['scanCm'], 5.)
        self.assertEqual(result['state'], 'review')

    def test_no_result_from_wall_changed_room_or_unrelated_views(self):
        a, b = view(), view(20)
        for before, after, ticket, home in [
                (a, b, 6, ZERO), (a, a, 7, ZERO), (a, b, 7, (.1,0,0)), (None,b,7,ZERO),
                (view(sides=False), view(20,sides=False),7,ZERO), (a,view(20,wall=3.),7,ZERO)]:
            check = compare_home(before, after, ticket, home, ZERO)
            self.assertEqual(check['state'], 'inconclusive', check)
            self.assertNotIn('scanCm', check)


class PassiveObserver(unittest.TestCase):
    def setUp(self):
        self.reader = Mock(return_value=view())
        self.feedback = Mock(return_value=dict(pose=ZERO, odom_pose=ZERO))
        self.s = RouteService(ROOT,threading.RLock(),self.feedback,self.reader)
        self.s.state.update(routeId='loop',reason='Returned to start',startPose=ZERO,
                            pose=ZERO,odomPose=ZERO)
        self.s.home_reference = view()
        self.reader.return_value = view(20)

    @patch('builtins.print')
    def test_regular_dashboard_start_captures_explicit_pose_but_no_resume(self, log):
        data = dict(id='abcdefgh',goals=[[1,0],[2,0]],level=0,loopToStart=True,startPose=list(ZERO))
        drive = Mock(return_value=(200,dict(online=True,armed=True,level=0)))
        with patch.object(self.s,'_spawn'), patch('route_service.threading.Thread'):
            self.assertEqual(self.s.start(data,drive)[0], 200)
            self.reader.assert_called_once_with(None)
            self.assertIsNotNone(self.s.home_reference)
            self.s.proc = None
            self.assertEqual(self.s.start(dict(data,first=1),drive)[0], 200)
            self.assertIsNone(self.s.home_reference)
            self.reader.assert_called_once_with(None)

    @patch('builtins.print')
    def test_observation_only_adds_summary(self, log):
        original = self.s.state.copy()
        self.s.settled_check('loop', 7)
        status = self.s.status()
        self.assertEqual(status['homeCheck']['state'], 'agrees')
        self.assertNotIn('points', json.dumps(status))
        self.assertEqual(self.s.state,dict(original,homeCheck=status['homeCheck']))
        self.assertIsNone(self.s.proc)

    @patch('builtins.print')
    def test_discard_result_if_route_or_session_changes_during_fit(self, log):
        self.feedback.side_effect = [self.feedback.return_value,None]
        self.s.settled_check('loop',7)
        self.assertNotIn('homeCheck',self.s.state)
        self.feedback.side_effect = None
        def supersede(*args):
            self.s.state = dict(routeId='other')
            return dict(state='agrees')
        with patch('route_service.compare_home', side_effect=supersede):
            self.s.settled_check('loop',7)
        self.assertEqual(self.s.state,dict(routeId='other'))
        log.assert_not_called()

    @patch('builtins.print')
    def test_reject_incomplete_packet_during_fit(self, log):
        self.feedback.side_effect = [self.feedback.return_value, dict(pose=ZERO)]
        self.s.settled_check('loop',7)
        self.assertNotIn('homeCheck',self.s.state)

    @patch('builtins.print')
    def test_reject_correction_during_fit(self, log):
        self.feedback.side_effect = [self.feedback.return_value, dict(pose=(.025,0,0), odom_pose=ZERO)]
        self.s.settled_check('loop',7)
        self.assertEqual(self.s.state['homeCheck']['state'],'inconclusive')

    @patch('builtins.print')
    def test_refuse_to_fit_after_wheels_moved(self, log):
        self.s.state['odomPose'] = (.04,0,0)
        self.s.settled_check('loop',7)
        self.assertEqual(self.s.state['homeCheck']['state'],'inconclusive')
        self.reader.assert_not_called()
