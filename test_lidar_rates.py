from unittest import TestCase
from lidar_rates import ScanRate


class Rates(TestCase):
    def setUp(self):
        self.p = ScanRate(['D','F'])
    def tick(self,t,l=0,r=0,armed=False,lag=20,period=None):
        d=dict(online=True,rpm=[l,r],armed=armed,rpm_stamp_ms=t*1000-lag)
        return self.p.update(t,t*1000,d,period or 60/self.p.rpm)
    def test_park_then_motion(self):
        self.assertIsNone(self.tick(0))
        self.assertIsNone(self.tick(2.9))
        self.assertEqual(self.tick(3.1),b'D')
        self.assertEqual(self.tick(4,armed=True),b'N')
        self.assertIsNone(self.tick(5,20,20,True))
        self.assertIsNone(self.tick(6,12,-12,True))
        self.assertEqual(self.tick(6.4,12,-12,True),b'F')
        self.assertIsNone(self.tick(7,7,-7,True))
        self.assertIsNone(self.tick(8,20,20,True))
        self.assertEqual(self.tick(9.6,20,20,True),b'N')
    def test_stale_returns_to_nominal(self):
        self.tick(0)
        self.tick(4)
        self.assertEqual(self.tick(5,lag=1000),b'N')
        self.assertIsNone(self.tick(8,40,40,True))
        self.assertEqual(self.tick(8.5,40,40,True),b'F')
        self.assertEqual(self.tick(9,40,40,True,500),b'N')
    def test_bad_period_disables_mode(self):
        self.tick(0);self.tick(4)
        for i in range(3):cmd=self.tick(7+i*.1,period=.10)
        self.assertEqual(cmd,b'N')
        self.assertNotIn('D',self.p.allowed)
        self.assertIsNone(self.tick(12))
    def test_only_tested_modes(self):
        self.p=ScanRate([])
        for i in range(10):self.assertIsNone(self.tick(i))
        for i in range(10,20):self.assertIsNone(self.tick(i,50,50,True))


class Density(TestCase):
    def test_no_feedback_across_motion_or_gaps(self):
        from lidar_rates import MappingSweeps
        s = MappingSweeps()
        raw=[1.,float('inf'),1.01,1.,float('inf'),3.]
        self.assertEqual(s.update({'stamp':1.},[1.]*6,True),{})
        self.assertEqual(s.update({'stamp':1.1},raw,True),{1:1.})
        self.assertEqual(s.update({'stamp':1.2},raw,True),{1:1.})
        self.assertEqual(s.update({'stamp':1.3},raw,True),{})
        s.update({'stamp':1.4},[1.]*6,True)
        self.assertEqual(s.update({'stamp':1.5},raw,False),{})
        self.assertEqual(s.update({'stamp':1.6},raw,True),{})
        s.update({'stamp':1.7},[1.]*6,True)
        self.assertEqual(s.update({'stamp':2.1},raw,True),{})
    def test_standstill_only(self):
        from lidar_rates import stable_pose
        d=dict(online=True,armed=False,rpm_stamp_ms=999,rpm=[0,0])
        m=dict(wheels_online=True,odom_stamp_ms=980,odom_pose=[0.,.1,0.],reset={'ticket':4})
        g=dict(stamp=.99,rate=.001)
        self.assertEqual(stable_pose(d,m,g,1.,1000),[4,0.,.1,0.])
        self.assertIsNone(stable_pose(dict(d,armed=True),m,g,1.,1000))
        self.assertIsNone(stable_pose(d,m,dict(g,rate=.1),1.,1000))
        self.assertIsNone(stable_pose(d,m,g,2.,2000))
