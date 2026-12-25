import json, math, threading, time, tempfile, unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch
import numpy as np
import test_map_sweep, test_map_library
from map_library import MapLibrary, NeedsSeed, AlignmentInvalidated, SweepUnmatched
from map_alignment import changed_sectors, structural_view, wall_scan, WallMatch
from map_matching import prepare_map, match_scan

class Selection(unittest.TestCase):
    open=test_map_library.LibraryTests.open
    start=test_map_library.LibraryTests.start
    def setUp(self):
        test_map_library.LibraryTests.setUp(self)
        self.identity=self.start('save',{'name':'Floor'})['id']
        self.sweep=self.library.sweep=Mock()
        self.library.restore=Mock()
        self.library.instance='a'
        self.data=dict(id=self.identity,scanKey='f'*32,autoLocate=True)
    def run_pick(self):
        with patch('map_matching.prepare_map'):
            return self.start('load',self.data)
    def test_parked_fix_avoids_actuation(self):
        self.library.locate_parked=Mock(return_value=([1.,1.,0.],None))
        self.assertEqual(self.run_pick()['state'],'done')
        self.sweep.run.assert_not_called()
        self.sweep.cancel.assert_called_once()
        self.library.restore.assert_called_once()
    def test_no_auto_without_explicit_lease(self):
        for extra in [dict(scanKey=None),dict(search=True),dict(autoLocate=1),dict(seed=[0,0,0])]:
            with self.assertRaises(ValueError): self.library.begin('load',{**self.data,**extra})
        self.sweep.request.assert_not_called()
    def test_cancelled_or_moved_no_spin(self):
        self.library.locate_parked=Mock(side_effect=AlignmentInvalidated('Moved'))
        self.assertEqual(self.run_pick()['state'],'needs_seed')
        self.library.locate_parked.side_effect=NeedsSeed('Weak scan')
        self.sweep.check.side_effect=[None,NeedsSeed('Stopped')]
        self.assertEqual(self.run_pick()['state'],'needs_seed')
        self.sweep.run.assert_not_called()
        self.library.restore.assert_not_called()
    def test_failed_scan_auto_search_and_single_verified_return(self):
        self.library.active_id=None
        self.library.unverified=True
        self.library.locate_parked=Mock(side_effect=NeedsSeed('Weak scan'))
        ex=SweepUnmatched('poor',[0,0,0],time.monotonic()-1,[(0,{})])
        ex.end=Mock()
        self.sweep.run.side_effect=ex
        self.library.localize_grid=Mock(side_effect=NeedsSeed('Not enough support'))
        plan=Mock(delta=.7)
        plan.locate.return_value=([0,1,0],None,'heading')
        with patch('search_return.SearchPlan.propose',return_value=plan):
            result=self.run_pick()
        self.assertEqual(result['state'],'done',result)
        self.sweep.request.assert_called_once()
        self.sweep.run.assert_called_once()
        self.assertTrue(self.sweep.run.call_args.kwargs['keep_lease'])
        plan.locate.assert_called_once()
        self.library.restore.assert_called_once()
        plan.return_to_start.assert_called_once()
        self.assertIsNone(self.library.search_plan)
    def test_force_scan_skips_parked_attempt(self):
        self.data.pop('autoLocate')
        self.library.locate_parked=Mock()
        self.sweep.run.side_effect=NeedsSeed('Blocked')
        self.assertEqual(self.run_pick()['message'],'Blocked')
        self.library.locate_parked.assert_not_called()
        self.sweep.run.assert_called_once()
        self.library.restore.assert_not_called()
    def test_live_lease_stops_and_disarms_between_turns(self):
        b=test_map_sweep.Bot('ok')
        clock=SimpleNamespace(time=lambda:b.time,monotonic=lambda:b.time,sleep=b.sleep)
        with patch('map_sweep.time',clock),patch('map_sweep.match_scan',return_value={'status':'matched','pose':[0.,1.,0.]}):
            b.runner.request('a'*32)
            b.runner.run({},keep_lease=True)
            self.assertFalse(b.armed)
            self.assertEqual(b.log[-1],'/stop')
            b.runner.check()
            b.runner.cancel()
            with self.assertRaises(NeedsSeed): b.runner.check()
