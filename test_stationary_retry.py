import time
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

from floor_consensus import FloorMatch
from map_alignment import DenseMatch
from map_library import MapLibrary, AlignmentInvalidated, FloorRestoreMismatch, NeedsSeed


class StationaryRetry(unittest.TestCase):
    def setUp(self):
        self.lib = MapLibrary(Path('/nonexistent'), None, None, None, None)
        self.lib.instance = 'bridge'
        self.lib.selected_id = 'map'
        self.target = Path('map')
        self.initial = [-1.0795, 5.9955, 1.2356]
        self.ros = [-1.0253, 5.9449, 1.2713]
        self.second = [-1.0194, 5.94, 1.2915]
        self.odom = [0.,0.,0.]
        self.evidence = FloorMatch(self.initial,'bridge',self.odom,time.monotonic(),'reference',None,None)
        self.dense = DenseMatch(self.second,'bridge',self.odom,time.monotonic())
        self.packet = dict(odom_pose=list(self.odom),pose=self.ros,wheels_online=True)
        self.lib.fresh_scan = Mock(return_value=(True,self.packet,None,None))
        self.lib.reference_fix = Mock(return_value=(self.second,self.dense))
        self.lib.restore = Mock()
        self.lib.sweep = Mock()

    def retry(self):
        self.lib.retry_parked_floor(self.target, 'current', self.evidence)

    def test_one_normal_load_uses_independent_reference_and_current(self):
        self.retry()
        self.lib.reference_fix.assert_called_once_with('reference','current','bridge')
        self.lib.restore.assert_called_once_with(self.target,'reference',self.second,
                                                 sweep_match=self.dense,active_grid='current')
        self.assertEqual([],self.lib.sweep.mock_calls)

    def test_second_failure_is_not_retried(self):
        self.lib.restore.side_effect = RuntimeError('unverified')
        with self.assertRaises(RuntimeError):
            self.retry()
        self.lib.restore.assert_called_once()

    def test_disagreement_arm_motion_or_restart_cannot_retry(self):
        for field,value in [('pose',[3,5,0]), ('odom_pose',[.07,0,0]), ('wheels_online',False)]:
            with patch.dict(self.packet,{field:value}), self.assertRaises(AlignmentInvalidated):
                self.retry()
        with patch.object(self.lib,'instance','restarted'), self.assertRaises(AlignmentInvalidated):
            self.retry()
        with patch.object(self.lib,'selected_id','other'), self.assertRaises(AlignmentInvalidated):
            self.retry()
        self.lib.reference_fix.return_value = ([1.,5.,0.],self.dense)
        with self.assertRaises(NeedsSeed):
            self.retry()
        self.lib.fresh_scan.side_effect = RuntimeError('Press Stop')
        with self.assertRaises(RuntimeError):
            self.retry()
        self.lib.restore.assert_not_called()
        self.assertEqual([],self.lib.sweep.mock_calls)

    def test_load_retries_once_and_only_rolls_back_on_failure(self):
        import test_map_library as fixtures
        for fail in (False, True):
            with self.subTest(fail=fail):
                case = fixtures.LibraryTests()
                case.setUp()
                self.addCleanup(case.doCleanups)
                lib = case.library
                identity = case.start('save', {'name':'Test floor'})['id']
                lib.instance = 'bridge'
                lib.active_id = None
                lib.unverified = True
                lib.sweep = Mock()
                lib.find_position = Mock(return_value=(self.initial, self.evidence))
                lib.fresh_scan = self.lib.fresh_scan
                lib.reference_fix = self.lib.reference_fix
                lib.localize = Mock(return_value=self.initial)
                lib.restore = Mock(side_effect=[FloorRestoreMismatch('shift'),
                                                RuntimeError('second failure') if fail else None,
                                                None])
                with patch('map_matching.prepare_map', return_value='current'):
                    answer = case.start('load',dict(id=identity,autoLocate=True,scanKey='c'*32))
                self.assertEqual('error' if fail else 'done', answer['state'])
                self.assertEqual(lib.active_id,None if fail else identity)
                self.assertEqual(lib.restore.call_count, 3 if fail else 2)
                self.assertEqual(lib.restore.call_args_list[1].kwargs['active_grid'],'current')
                self.assertEqual(lib.blocked,fail)
                self.assertFalse(lib.recovery.exists())
                lib.sweep.run.assert_not_called()
                lib.reference_fix.assert_called_once()
                lib.reference_fix.reset_mock()
