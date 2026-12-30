import math
import unittest
from unittest.mock import Mock
from map_demand import MapDemand, frontier_ahead

class DemandTest(unittest.TestCase):
    def setUp(self):
        self.d = MapDemand()
        self.key = (2,3)
        self.d.accepted(self.key, ('floor',1))
        self.assertTrue(self.need(10))
        self.d.accepted(self.key, ('floor',1))
        self.assertFalse(self.need(13))

    def need(self, t, healthy=True, key=None, gyro=None, frontier=None, **change):
        w = dict(armed=False,online=True,rpm=[0,0],odom_rpm=[0,0],rpm_mono_ms=t*1000)
        w.update(change)
        return self.d.needed(t,key or self.key,w,gyro if gyro is not None else dict(rate=0,stamp=t),
                             healthy,frontier=frontier)

    def test_fresh_only(self):
        for update in [dict(armed=True),dict(online=False),dict(rpm=[1,0]),dict(odom_rpm=[0,.1]),
                       dict(rpm_mono_ms=1000),dict(rpm_mono_ms=None),dict(armed=None),
                       dict(gyro={}),dict(gyro=dict(rate=.2,stamp=14)),dict(gyro=dict(rate=0,stamp=13))]:
            with self.subTest(update=update):
                self.assertFalse(self.need(13))
                self.assertTrue(self.need(14,**update))
                self.need(10)
                self.d.accepted(self.key,('floor',1))

    def test_refresh_and_epoch(self):
        self.assertFalse(self.need(24.9))
        self.assertTrue(self.need(25))
        self.assertTrue(self.need(26))
        self.d.accepted(self.key,('floor',1))
        self.assertFalse(self.need(27))
        self.assertTrue(self.need(27.1,key=(2,4)))
        self.assertTrue(self.need(30,key=(3,3)))

    def test_new_pose_and_changed_map(self):
        self.d.refresh=True
        self.assertTrue(self.need(14))
        self.d.accepted(self.key,('floor',2))
        self.assertTrue(self.need(15))
        self.assertTrue(self.need(19))
        self.d.accepted(self.key,('floor',2))
        self.assertFalse(self.need(20))
        self.assertTrue(self.need(20.01,healthy=False))

    def test_known_floor_has_no_rebuilds_despite_continuous_graph_changes(self):
        probe = Mock(return_value=False)
        for i in range(1800):
            self.d.refresh = True
            self.assertFalse(self.need(14+i/10,armed=True,rpm=[12,12],frontier=probe))
        self.assertLessEqual(probe.call_count,360)
        # A short pause between commands does not wake the full floor.
        self.assertFalse(self.need(194,armed=True))
        self.assertFalse(self.need(194.2,armed=True,rpm=[-7,7],frontier=probe))
        self.assertFalse(self.need(194.5,armed=True))
        self.assertTrue(self.need(195.3,armed=True))

    def test_turn_does_not_trigger_exploration_and_disarm_wakes_immediately(self):
        self.d.refresh = True
        probe = Mock(return_value=True)
        self.assertFalse(self.need(14,armed=True,rpm=[-8,8],frontier=probe))
        self.assertFalse(self.need(15,armed=True,gyro=dict(stamp=15,rate=.2),frontier=probe))
        probe.assert_not_called()
        self.assertTrue(self.need(15.1))

    def test_frontier_requests_one_acknowledged_grid_then_cools_down(self):
        probe = Mock(return_value=True)
        def reverse(t):
            self.d.refresh = True
            return self.need(t,armed=True,rpm=[-8,-8],frontier=probe)
        self.assertTrue(reverse(14))
        self.assertTrue(reverse(21))
        probe.assert_called_once_with(-1)
        self.d.accepted(self.key, ('floor',2))
        self.assertFalse(reverse(21.1))
        self.assertFalse(reverse(25.9))
        self.assertTrue(reverse(26))
        self.assertEqual(probe.call_count,2)

    def test_load_restart_and_missing_base_take_priority_over_motion(self):
        motion = dict(armed=True,rpm=[5,5])
        self.assertFalse(self.need(14,**motion))
        self.assertTrue(self.need(14.1,healthy=False,**motion))
        self.assertTrue(self.need(15,key=(3,4),**motion))
        self.d.accepted((3,4),'new')
        self.assertFalse(self.need(16,key=(3,4),**motion))


class FrontierTest(unittest.TestCase):
    def test_cell_budget_is_independent_of_floor_size(self):
        class Cells:
            count = 0
            def __getitem__(self, i):
                self.count += 1
                return 0
        for width in (320,3346,4096):
            cells = Cells()
            self.assertFalse(frontier_ahead((.01,0,0,0,width,width,cells),(1,1,0),1))
            self.assertEqual(cells.count,36)

    def test_rotated_floor_edges_unknowns_and_wall(self):
        # Heading matches the rotated floor's local +x.
        width=32
        cells=[0]*(width*width)
        grid=(.125,math.pi/2,10,5,width,width,cells)
        pose=(7.95,6.04,math.pi/2)
        self.assertFalse(frontier_ahead(grid,pose,1))
        self.assertTrue(frontier_ahead(grid,pose,-1))
        for i in (10,11):
            cells[16*width+i]=-1
        self.assertFalse(frontier_ahead(grid,pose,1))
        cells[16*width+12]=-1
        self.assertTrue(frontier_ahead(grid,pose,1))
        cells[16*width+9]=100
        self.assertFalse(frontier_ahead(grid,pose,1))
