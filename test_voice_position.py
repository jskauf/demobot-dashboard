from unittest import TestCase
import threading,time
from unittest.mock import Mock
from position_guard import PositionGuard

class PositionTest(TestCase):
    def test_short_relative_move_support(self):
        lib=Mock(instance='ros',active_id='floor',selected_id='floor',unverified=False,awaiting_restore=False,
                 operation={'state':'done'},condition=threading.Condition(),position_status=None)
        guard=PositionGuard(lib,lambda:1,Mock(),threading.Event())
        def tick(i,**kw):
            obs=dict(state='uncertain',stamp=1000+i*.2,scan_id=i,known=114,sectors=4,median=.081,
                     pose=[0.,0.,0.],odom=[1.,1.,0.],support=.596,drift=False,confirmed=False)
            guard.report(guard.context(),{**obs,**kw})
            return lib.position_status['stationarySupport']
        for i in range(1,6):self.assertFalse(tick(i))
        self.assertTrue(tick(6))
        self.assertFalse(tick(6))
        for i,change in enumerate([dict(drift=True),dict(known=5),dict(sectors=1),dict(median=.2),
                                    dict(odom=[2.,0.,0.]),dict(state='unknown'),dict(support=.34)]):
            n=20+10*i
            for j in range(n,n+5):tick(j)
            self.assertTrue(tick(n+5))
            self.assertFalse(tick(n+6,**change))
