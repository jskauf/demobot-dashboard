"""No hardware or ROS. Test evidence handoff, stop conditions and rollback."""
import json
import tempfile
import threading
import time
import unittest
from unittest.mock import Mock,patch
from pathlib import Path
from map_alignment import DenseMatch
from map_library import MapLibrary, NeedsSeed
from position_guard import PositionGuard


class CorrectionTest(unittest.TestCase):
    def setUp(self):
        root = tempfile.TemporaryDirectory()
        self.addCleanup(root.cleanup)
        self.root = Path(root.name)
        self.key = ('bridge','a'*32,4)
        self.ticket = 4
        self.odom = [0.,0.,0.]
        self.estimate = [1.,0.,0.]
        self.suspend = Mock()
        self.stop = threading.Event()
        self.lib = lib = MapLibrary(self.root,threading.RLock(),self.frame,lambda a: '',Mock())
        lib.instance,lib.active_id,_ = self.key
        lib.selected_id = lib.active_id
        self.make_meta(lib.active_id)
        self.guard = PositionGuard(lib,lambda:self.ticket,self.suspend,self.stop)
        self.data = dict(state='disagree',drift=True,confirmed=True,stamp=time.time(),
                         pose=[0.,0.,0.],odom=self.odom,proposal=self.estimate,heldout=.78)
        self.addCleanup(self.stop.set)

    def frame(self):
        now = time.time()
        p={k:now*1000 for k in ('odom_stamp_ms','pose_stamp_ms','pose_received_ms','map_odom_stamp_ms')}
        p.update(odom_pose=self.odom,wheels_online=True,pose=list(self.odom))
        return {'id':3},p,dict(id=10,stamp=now),{}

    def make_meta(self,k,parent=None):
        path = self.root/k
        path.mkdir()
        (path/'meta.json').write_text(json.dumps(dict(id=k,replaces=parent,backup=False)))
        (path/'preview.json').write_text('{}')

    def test_stale_ambiguous_or_unmapped_never_stops_or_loads(self):
        for fields in (dict(confirmed=False),dict(state='unknown'),dict(stamp=time.time()-2),
                       dict(proposal=self.odom),dict(heldout=.49),dict(proposal=[1.,0.,float('nan')])):
            self.guard.report(self.key,{**self.data,**fields})
        self.ticket += 1
        self.guard.report(self.key,self.data)
        self.assertIsNone(self.guard.worker)
        self.assertFalse(self.lib.blocked)
        self.suspend.assert_not_called()

    def test_persistent_conflict_protects_waypoints_until_matches_recover(self):
        obs=dict(self.data,confirmed=False,known=125,hits=21,median=.385)
        with patch('position_guard.time.monotonic',side_effect=[10,10,17]):
            self.guard.report(self.key,obs)
            self.assertTrue(self.lib.wall_conflict)
            self.assertFalse(self.lib.position_status['ambiguous'])
            self.guard.report(self.key,obs)
        self.assertTrue(self.lib.status()['navigationBlocked'])
        self.assertEqual(self.lib.position_status['hits'],21)
        self.guard.report(self.key,dict(obs,state='unknown'))
        self.assertTrue(self.lib.wall_conflict)
        self.guard.report(self.key,dict(obs,state='agree',drift=False))
        self.assertFalse(self.lib.status()['navigationBlocked'])
        self.suspend.assert_not_called()

    def test_residual_conflict_requires_same_session_drift_and_verified_proposal(self):
        remaining = dict(self.data,state='uncertain',known=109,sectors=5,support=.31,median=.13)
        self.guard.report(self.key,remaining)
        self.assertIsNone(self.guard.worker)
        self.guard.report(self.key,dict(self.data,confirmed=False))
        for fields in (dict(confirmed=False), dict(known=59), dict(sectors=2),
                       dict(support=.45),dict(heldout=.59),dict(stamp=time.time()-2)):
            self.guard.report(self.key,{**remaining,**fields})
            self.assertIsNone(self.guard.worker)
        self.ticket += 1
        key = (*self.key[:2],self.ticket)
        self.guard.report(key,remaining)
        self.assertIsNone(self.guard.worker)
        self.guard.report(key,dict(self.data,confirmed=False))
        self.lib.parked = lambda a: 'armed'
        self.lib.run = Mock()
        self.guard.report(key,remaining)
        self.assertIsNotNone(self.guard.worker)
        self.stop.wait(.20)
        self.stop.set()
        self.guard.worker.join(1.)
        self.suspend.assert_called_once()
        self.lib.run.assert_not_called()

    def test_changed_origin_is_rejected(self):
        self.odom = [5.,0.,0.]
        self.guard.report(self.key,self.data)
        self.guard.worker.join(1.)
        self.suspend.assert_not_called()
        self.assertFalse(self.lib.blocked)

    def test_disarmed_required_even_after_autonomy_suspended(self):
        self.lib.parked = lambda a: 'armed'
        self.lib.run = Mock()
        self.guard.report(self.key,self.data)
        time.sleep(.25)
        self.stop.set()
        self.guard.worker.join(1.)
        self.assertTrue(self.lib.blocked)
        self.lib.run.assert_not_called()
        self.suspend.assert_called_once()

    def test_only_ancestor_can_be_reference(self):
        other = 'b'*32
        self.make_meta(other)
        (self.root/'trusted-reference.json').write_text(json.dumps({'id':other}))
        self.assertEqual(self.lib.reference_id(self.key[1]),self.key[1])
        nxt='c'*32
        self.make_meta(nxt,other)
        self.assertEqual(self.lib.reference_id(nxt),other)

    def exercise(self,candidate,failed=False):
        lib = self.lib
        lib.save = Mock(return_value=(self.root/('d'*32),self.odom))
        lib.parked_dense = Mock(return_value=(candidate,DenseMatch(candidate,lib.instance,self.odom,time.monotonic())))
        lib.fresh_scan = Mock(side_effect=lambda **kw:self.frame())
        lib.restore = Mock(side_effect=NeedsSeed('Unverified') if failed else None)
        lib.localize = Mock(side_effect=NeedsSeed('Recovery held'))
        lib.sweep = Mock()
        with patch('map_matching.prepare_map',return_value={}):
            self.guard.report(self.key,self.data)
            self.guard.worker.join(2.)
            self.assertFalse(self.guard.worker.is_alive())
        self.suspend.assert_called_once()
        lib.sweep.request.assert_not_called()
        lib.parked_dense.assert_called_with({},lib.instance,False)

    def test_fresh_parked_fit_before_graph_load(self):
        self.exercise(self.estimate)
        self.lib.save.assert_called_once()
        self.lib.restore.assert_called_once()
        self.assertEqual(self.lib.operation['state'],'done')
        self.assertFalse(self.lib.blocked)
        self.assertFalse(self.lib.recovery.exists())

    def test_fresh_parked_mismatch_keeps_navigation_blocked(self):
        self.exercise([1.3,1.,0.])
        self.lib.restore.assert_not_called()
        self.lib.save.assert_not_called()
        self.assertTrue(self.lib.blocked)
        self.guard.report(self.key,{**self.data,'stamp':time.time()})
        self.assertEqual(self.lib.parked_dense.call_count,1)

    def test_bad_post_restore_keeps_graph_backup_and_block(self):
        self.exercise(self.estimate,True)
        self.assertTrue(self.lib.recovery.exists())
        self.assertTrue(self.lib.blocked)
        self.assertIsNone(self.guard.context())
