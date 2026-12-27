from pathlib import Path
from tempfile import TemporaryDirectory
from unittest import TestCase
from lidar_rates import ScanRate


class Rates(TestCase):
    def setUp(self):
        self.p = ScanRate(['D','F'], c1=True)
        self.now = 0.

    def tick(self,l=0,r=0,armed=False,lag=20,period=None):
        self.now += .1
        wall = self.now*1000
        d=dict(online=True,rpm=[l,r],armed=armed,rpm_stamp_ms=wall-lag)
        return self.p.update(self.now, wall, d, 60/self.p.rpm if period is None else period)

    def steps(self,n,*args,**kwargs):
        return list(filter(None,(self.tick(*args,**kwargs) for _ in range(n))))

    def test_config(self):
        with TemporaryDirectory() as path:
            p = Path(path)/'lidar_rates.json'
            self.assertFalse(ScanRate.load(path).allowed)
            p.write_text('{"controller":"c1-serial","tested":["D","F"]}')
            self.assertTrue(ScanRate.load(path).c1)
            self.assertEqual(ScanRate.load(path).allowed,{'D','F'})
            p.write_text('{"controller":"unknown","tested":["D","F"]}')
            self.assertFalse(ScanRate.load(path).allowed)
            p.write_text('{"tested":["D","F"]}')
            self.assertFalse(ScanRate.load(path).c1)

    def test_park_then_motion(self):
        self.assertEqual(self.steps(30),[])
        self.assertEqual(self.steps(12),[b'D'])
        self.assertTrue(self.p.verified)
        self.assertAlmostEqual(self.p.measured,540)
        self.assertEqual(self.tick(armed=True),b'N')
        self.assertEqual(self.steps(9,20,20,True),[])
        self.assertEqual(self.steps(3,12,-12,True),[])
        self.assertEqual(self.steps(9,12,-12,True),[b'F'])
        self.assertEqual(self.steps(20,7,-7,True),[])
        self.assertEqual(self.steps(14,20,20,True),[])
        self.assertEqual(self.steps(3,20,20,True),[b'N'])

    def test_stale_returns_to_nominal(self):
        self.assertEqual(self.steps(40),[b'D'])
        self.assertEqual(self.tick(lag=1000),b'N')
        self.assertEqual(self.steps(15,40,40,True),[b'F'])
        self.assertEqual(self.tick(40,40,True,500),b'N')

    def test_disarm_after_fast(self):
        self.assertEqual(self.steps(18,42,42,True),[b'F'])
        self.assertEqual(self.tick(),b'N')
        self.assertEqual(self.steps(40),[b'D'])

    def test_missed_optional_retried_then_disabled(self):
        self.assertEqual(self.steps(85,period=.1),[b'D',b'D',b'N'])
        self.assertEqual(self.p.allowed,{'F'})
        self.assertEqual(self.steps(50),[])

    def test_confirm_nominal_before_other_switch(self):
        self.assertEqual(self.steps(40),[b'D'])
        self.assertEqual(self.steps(25,40,40,True,period=1/9),[b'N',b'N'])
        self.assertEqual(self.steps(10,40,40,True),[b'F'])
        self.assertTrue(self.p.verified)

    def test_nominal_locked_after_bounded_retries(self):
        self.steps(40)
        self.assertEqual(self.steps(120,40,40,True,period=1/9),[b'N',b'N',b'N'])
        self.assertTrue(self.p.failed)
        self.assertFalse(self.p.allowed)
        self.assertFalse(self.p.verified)
        self.assertAlmostEqual(self.p.measured,540)
        self.assertEqual(self.steps(100),[])

    def test_empty_or_invalid_period_is_not_a_confirmation(self):
        self.steps(44)
        for period in (float('nan'),0,-.01,.23):
            self.assertIsNone(self.tick(period=period))
            self.assertFalse(self.p.verified)
            self.assertIsNone(self.p.measured)
            self.assertEqual(self.steps(6),[])
            self.assertTrue(self.p.verified)
        self.assertEqual(self.steps(25,period=0),[b'N'])

    def test_one_slow_scan_does_not_change_rate(self):
        self.steps(44)
        self.assertIsNone(self.tick(period=.1))
        self.assertTrue(self.p.verified)
        self.assertEqual(self.steps(32),[])

    def test_only_tested_modes(self):
        self.p=ScanRate([])
        self.assertEqual(self.steps(75),[])
        self.assertEqual(self.steps(75,40,40,True),[])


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
