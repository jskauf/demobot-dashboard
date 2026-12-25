from unittest.mock import Mock, patch
import test_map_library as fixtures
from map_library import NeedsSeed
import unittest

class TestScanFlow(unittest.TestCase):
    setUp=fixtures.LibraryTests.setUp
    open=fixtures.LibraryTests.open
    start=fixtures.LibraryTests.start
    def test_auto_only_after_failed_explicit_pick(self):
        target=self.start('save',{'name':'Main'})['id']
        sweep=self.library.sweep=Mock()
        with patch('map_matching.prepare_map'),patch.object(self.library,'localize',side_effect=NeedsSeed('no match')):
            self.start('load',{'id':target})
            sweep.run.assert_not_called()
            self.start('load',{'id':target,'seed':[2,3,0]})
            sweep.run.assert_not_called()
            sweep.run.side_effect=NeedsSeed('Blocked')
            result=self.start('load',{'id':target,'scanKey':'a'*32})
            sweep.run.assert_called_once()
            self.assertEqual(result['scanReason'],'Blocked')
            self.assertEqual(result['state'],'needs_seed')
            self.assertEqual(len(self.calls),1)
    def test_explicit_pick_always_turns_even_when_stationary_would_match(self):
        target=self.start('save',{'name':'Main'})['id']
        sweep=self.library.sweep=Mock()
        sweep.run.return_value=Mock(pose=[0,1,0])
        with patch('map_matching.prepare_map'),patch.object(self.library,'localize',return_value=[0,1,0]) as locate,patch.object(self.library,'restore'),patch.object(self.library,'verify_sweep'):
            self.assertEqual(self.start('load',{'id':target,'scanKey':'a'*32})['state'],'done')
            sweep.run.assert_called_once()
            locate.assert_not_called()
    def test_sweep_reverified_before_restore(self):
        target=self.start('save',{'name':'Main'})['id']
        sweep=self.library.sweep=Mock()
        sweep.run.return_value=Mock(pose=[.1,.3,.4])
        with patch('map_matching.prepare_map'),patch.object(self.library,'localize',side_effect=NeedsSeed('uncertain')) as locate,patch.object(self.library,'verify_sweep') as verify,patch.object(self.library,'restore') as restore:
            self.assertEqual(self.start('load',{'id':target,'scanKey':'a'*32})['state'],'done')
            sweep.run.assert_called_once()
            locate.assert_not_called()
            verify.assert_called_once()
            self.assertIs(verify.call_args.args[1],sweep.run.return_value)
            self.assertEqual(restore.call_args.args[2],[.1,.3,.4])
            self.assertIs(restore.call_args.kwargs['sweep_match'],sweep.run.return_value)

class TestPanoramaConfirmation(unittest.TestCase):
    def setUp(self):
        import test_map_matching, time
        from map_sweep import SweepMatch
        f = test_map_matching.SavedMapMatchTest()
        f.setUp()
        self.grid, self.geo, self.pose = f.grid(False), f.geometry, f.expected()
        self.scan = {'id':1, 'points': f.scan['points']}
        self.evidence = SweepMatch(self.pose, self.scan, self.geo, self.scan, [0,0,0], time.monotonic())
        self.packet = dict(odom_pose=[0,0,0], pose=self.pose, wheels_online=True, odom_stamp_ms=510,
                           pose_stamp_ms=501, pose_received_ms=501, map_odom_stamp_ms=501)

    def test_consistent_partial_and_contradictory_scans(self):
        from map_matching import sweep_support
        # Only a sector is seen while stopped. A changed scene and an
        # incorrect map transform must fail independently.
        partial = {'points': [p for p in self.scan['points'] if p[0] <= 90 or p[0] >= 270]}
        from dataclasses import replace
        evidence = replace(self.evidence, final_scan=partial)
        ok, reason = sweep_support(self.grid,evidence,partial,self.geo,self.pose)
        self.assertTrue(ok,reason)
        self.assertFalse(sweep_support(self.grid,evidence,partial,self.geo,[0,0,0])[0])
        wrong = {'points': [[a,.45,q] for a,r,q in partial['points']]}
        self.assertFalse(sweep_support(self.grid,evidence,wrong,self.geo,self.pose)[0])
        self.assertFalse(sweep_support(self.grid,evidence,{'points':[]},self.geo,self.pose)[0])

    def test_confirm_three_distinct_fresh_frames_before_and_after(self):
        from map_library import MapLibrary
        for restored in [False,True]:
            lib=Mock()
            lib.fresh_scan.side_effect=[({'id':4},self.packet,dict(self.scan,id=i,stamp=i),self.geo) for i in (2,3,4)]
            MapLibrary.verify_sweep(lib,self.grid,self.evidence,500,restored)
            self.assertEqual([call.args for call in lib.fresh_scan.call_args_list],[(1,500),(2,2000),(3,3000)])

    def test_motion_and_expiry_invalidate_the_sweep(self):
        from map_library import MapLibrary
        from dataclasses import replace
        lib=Mock()
        lib.fresh_scan.return_value=({'id':2},dict(self.packet,odom_pose=[.2,0,0]),dict(self.scan,id=2,stamp=2),self.geo)
        with self.assertRaisesRegex(NeedsSeed,'Position changed'):
            MapLibrary.verify_sweep(lib,self.grid,self.evidence,500)
        with self.assertRaisesRegex(NeedsSeed,'expired'):
            MapLibrary.verify_sweep(lib,self.grid,replace(self.evidence,finished=self.evidence.finished-35),500)
