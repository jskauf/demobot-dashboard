import unittest
from map_demand import MapDemand

class DemandTest(unittest.TestCase):
    def setUp(self):
        self.d = MapDemand()
        self.key = (2,3)
        self.d.accepted(self.key, ('floor',1))
        self.assertTrue(self.need(10))
        self.d.accepted(self.key, ('floor',1))
        self.assertFalse(self.need(13))

    def need(self, t, healthy=True, key=None, gyro=None, **change):
        w = dict(armed=False,online=True,rpm=[0,0],odom_rpm=[0,0],rpm_mono_ms=t*1000)
        w.update(change)
        return self.d.needed(t,key or self.key,w,gyro if gyro is not None else dict(rate=0,stamp=t),healthy)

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
