"""Persistent graph and relocalization orchestration, with synthetic ROS acks."""
import json
from pathlib import Path
import tempfile
import threading
import time
import unittest
from unittest.mock import Mock, patch

from map_library import MapLibrary, NeedsSeed


class LibraryTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)/'library'
        self.snapshot = Mock(return_value=({'png': 'grid'}, {'pose': [0, 0, 0]}, {'id': 1}, {}))
        self.parked = Mock(return_value='')
        self.invalidate = Mock()
        self.library = self.open()
        self.calls = []
        def ros(action, path, pose=None):
            self.calls.append((action, path, pose))
            if action == 'save':
                for ext in ('data', 'posegraph'):
                    (path/('graph.'+ext)).write_bytes(b'graph')
            return {'ok':True}
        self.library.ros = Mock(side_effect=ros)

    def open(self):
        return MapLibrary(self.root, threading.RLock(), self.snapshot, self.parked, self.invalidate)

    def delayed_restore(self, frames, match=True):
        clock = [0.]
        self.snapshot.return_value = ({}, {'odom_pose':[0,0,0]}, {}, {})
        rows = iter(enumerate(frames, 1))
        def observe(*args):
            i, (elapsed, loaded, travel) = next(rows)
            clock[0] = elapsed
            ms = 100000 + round(elapsed * 1000)
            packet = dict(pose=[2,1,0] if loaded else [0,0,0], wheels_online=True,
                          odom_pose=[travel,0,0], pose_stamp_ms=ms, pose_received_ms=ms,
                          map_odom_stamp_ms=ms+300, odom_stamp_ms=ms)
            return {'tile':1}, packet, dict(id=i, stamp=ms/1000), {}
        self.library.fresh_scan = observe
        with patch('map_library.time') as timer, patch('map_matching.match_scan') as fit:
            timer.time.return_value = 100.
            timer.monotonic.side_effect = lambda: clock[0]
            fit.return_value = dict(status='matched' if match else 'insufficient',
                                    rays=80, score=.8, pose=[2,1,0], margin=.15)
            self.library.restore(self.root, {}, [2,1,0])
            return fit.call_count

    def test_first_solve_does_not_consume_post_load_checks(self):
        self.assertEqual(self.delayed_restore([(9,False,0),(11,False,0),
                                               (11.64,True,0),(11.8,True,0)]), 3)

    def test_wait_is_bounded_and_motion_still_invalidates(self):
        with self.assertRaisesRegex(RuntimeError,'Timed out waiting'):
            self.delayed_restore([(11,False,0),(20.1,True,0)])
        with self.assertRaisesRegex(NeedsSeed,'moved'):
            self.delayed_restore([(1,False,.04)])
        with self.assertRaisesRegex(RuntimeError,'could not be verified'):
            self.delayed_restore([(1,True,0),(5,False,0),(9,True,0),(11.1,True,0)], False)

    def start(self, action, data):
        code, _ = self.library.begin(action, data)
        self.assertEqual(code, 202)
        with self.library.condition:
            self.assertTrue(self.library.condition.wait_for(lambda: self.library.operation['state'] != 'working', 3))
        return self.library.operation.copy()

    def test_save_is_durable_selected_and_does_not_overwrite(self):
        record = self.start('save', {'name':'Main floor'})
        self.assertEqual(record['state'],'done',record)
        identity = record['id']
        self.assertEqual(self.library.preview(identity), {'png':'grid'})
        self.assertTrue((self.root/identity/'graph.data').is_file())
        self.assertEqual(self.library.begin('save', {'name':'main floor'})[0],409)
        new = self.open()
        self.assertEqual(new.selected_id, identity)
        self.assertTrue(new.blocked)
        self.assertEqual(new.rows()[0]['name'], 'Main floor')

    def test_save_excludes_navigation_from_acceptance_through_commit(self):
        # Block the graph callback while the drive lock is free, then block
        # metadata commit separately. An arm/start request may race either.
        lib=self.library
        entered,release=threading.Event(),threading.Event()
        committing,finish=threading.Event(),threading.Event()
        serialize=lib.ros.side_effect
        def pause(action,path,pose=None):
            entered.set()
            if not release.wait(3):
                raise RuntimeError('Test graph timeout')
            return serialize(action,path,pose)
        def capture(tile):
            committing.set()
            if not finish.wait(3):
                raise RuntimeError('Test commit timeout')
            return tile,None
        lib.ros.side_effect=pause
        lib.capture_floor=capture
        try:
            self.assertEqual(lib.begin('save',{'name':'Floor'})[0],202)
            for event in (entered,committing):
                self.assertTrue(event.wait(1))
                with lib.drive_lock:
                    self.assertTrue(lib.saving)
                    self.assertTrue(lib.blocked)
                    self.assertTrue(lib.status()['navigationBlocked'])
                    self.assertFalse(lib.loading)
                self.assertEqual(lib.begin('save',{'name':'Other'})[0],409)
                release.set()
        finally:
            release.set()
            finish.set()
        with lib.condition:
            self.assertTrue(lib.condition.wait_for(lambda: not lib.saving, 2))
            self.assertEqual(lib.operation['state'],'done')
            self.assertFalse(lib.blocked)

    def test_ros_timeout_retains_only_delivered_save_until_matching_completion(self):
        for delivered, restarted in ((False,False),(True,False),(True,True)):
            with self.subTest(delivered=delivered,restarted=restarted):
                lib=self.open()
                lib.bridge(None,'a'*32)
                sent=[]
                def timeout(*args,**kwargs):
                    if delivered:
                        sent.append(lib.bridge(None,'a'*32))
                    return False
                with patch.object(lib.condition,'wait_for',side_effect=timeout):
                    with self.assertRaisesRegex(RuntimeError,'timed out'):
                        lib.ros('save',self.root/'graph')
                self.assertIsNone(lib.request)
                self.assertEqual(lib.saving,delivered)
                self.assertEqual(lib.blocked,delivered)
                if delivered:
                    self.assertEqual(lib.begin('save',{'name':'Other'})[0],409)
                    self.assertIsNone(lib.bridge({'id':'wrong','ok':True},'a'*32))
                    self.assertIsNone(lib.bridge({'id':sent[0]['id'],'ok':None},'a'*32))
                    self.assertTrue(lib.saving)
                    if restarted:
                        lib.bridge(None,'b'*32)
                    else:
                        lib.bridge({'id':sent[0]['id'],'ok':False},'a'*32)
                    self.assertFalse(lib.saving)
                    self.assertFalse(lib.blocked)

    def test_updates_keep_one_name_and_retain_original_graph(self):
        original = self.start('save', {'name':'Floor'})['id']
        previous = self.library.rows()[0]
        old_request = {'id':original, 'savedMs':previous['savedMs']}
        self.assertEqual(self.library.begin('save', dict(old_request, savedMs=-1))[0],409)
        for n in range(2):
            self.snapshot.return_value = ({'png':str(n)}, {'pose':[0,0,0]}, {'id':1}, {})
            latest = self.start('save', {'id':previous['id'], 'savedMs':previous['savedMs']})
            self.assertEqual(latest['state'],'done',latest)
            previous, = self.library.rows()
            self.assertEqual((previous['id'],previous['name']), (latest['id'],'Floor'))
            self.assertEqual(self.open().selected_id,latest['id'])
            self.assertEqual(self.library.preview(latest['id']),{'png':str(n)})
            self.assertEqual(self.library.begin('save',old_request)[0],409)
        self.assertEqual(self.library.preview(original),{'png':'grid'})

    def test_legacy_revisions_survive_restart(self):
        original = self.start('save', {'name':'Floor'})['id']
        latest = original
        for _ in range(2):
            path, _ = self.library.save('@botbox-rev:'+latest)
            latest = path.name
        self.library.write_json(self.library.selection,{'id':latest})
        reopened = self.open()
        row, = reopened.status()['maps']
        self.assertEqual((row['name'],row['id']),('Floor',latest))
        self.assertEqual(reopened.selected_id,latest)

    def test_update_failure_preserves_previous_map(self):
        original = self.start('save', {'name':'Floor'})['id']
        previous = self.library.rows()[0]
        write = self.library.write_json
        def fail_selection(path, data):
            if path == self.library.selection:
                raise OSError('Disk full')
            write(path,data)
        self.library.write_json = fail_selection
        result = self.start('save', {'id':original, 'savedMs':previous['savedMs']})
        self.assertEqual(result['state'],'error')
        self.assertEqual(self.open().selected_id,original)
        self.assertEqual(self.library.rows(),[previous])

    def test_unsaved_partial_graph_is_never_listed(self):
        self.library.ros = Mock(return_value={'ok':True})
        self.assertEqual(self.start('save',{'name':'Floor'})['state'],'error')
        self.assertEqual(list(self.root.iterdir()),[])

    def test_reject_unsafe_paths_seed_and_motion(self):
        for name in ('../x', 'a/b', '', 'bad\x00'):
            with self.assertRaises(ValueError):
                self.library.begin('save',{'name':name})
        with self.assertRaises(ValueError):
            self.library.begin('load', {'id':'../../a'})
        target = self.start('save',{'name':'Map'})['id']
        with self.assertRaises(ValueError):
            self.library.begin('load',{'id':target,'seed':[0,float('nan'),1]})
        self.parked.return_value = 'Press Stop'
        self.assertEqual(self.library.begin('load', {'id':target})[0],409)

    def test_ambiguous_preflight_does_not_replace_live_graph(self):
        identity = self.start('save',{'name':'Target'})['id']
        with patch('map_matching.prepare_map'), patch.object(self.library,'localize',side_effect=NeedsSeed('Two similar rooms')):
            result = self.start('load', {'id':identity})
        self.assertEqual(result['state'],'needs_seed')
        self.assertEqual([op for op,_,_ in self.calls],['save'])
        self.assertFalse(self.library.blocked)

    def test_scan_pose_and_backup_used_before_target_then_persisted(self):
        target = self.start('save',{'name':'Target'})['id']
        self.library.active_id = None
        distinct = [3, 5, .2]
        with patch('map_matching.prepare_map'), patch.object(self.library,'localize',return_value=distinct), \
                patch.object(self.library,'restore') as restore:
            out = self.start('load', {'id':target})
        self.assertEqual(out['state'],'done',out)
        self.assertEqual(restore.call_args.args[0].name,target)
        self.assertEqual(restore.call_args.args[2],distinct)
        self.assertEqual(sum(x['backup'] for x in self.library.rows()),1)
        self.assertEqual(self.open().selected_id,target)
        self.assertFalse(self.library.blocked)

    def test_failed_rollback_remains_blocked_across_process_restart(self):
        target = self.start('save',{'name':'Target'})['id']
        with patch('map_matching.prepare_map'), patch.object(self.library,'localize',return_value=[0,0,0]), \
                patch.object(self.library,'restore',side_effect=RuntimeError('No fresh transform')):
            out=self.start('load',{'id':target})
        self.assertEqual(out['state'],'error')
        self.assertTrue(self.library.blocked)
        self.assertTrue(self.open().blocked)
        self.assertIn('Recovery needs localization',out['message'])
        self.library.reset_done()
        self.assertFalse(self.open().blocked)

    def test_bridge_requests_match_only_the_current_id(self):
        name = self.start('save',{'name':'Once'})['id']
        fresh = self.open()
        result = []
        job = threading.Thread(target=lambda: result.append(fresh.ros('save', self.root/name)))
        job.start()
        deadline=time.monotonic()+1
        while not fresh.request and time.monotonic()<deadline:
            time.sleep(.005)
        command = fresh.bridge({'id':'other','ok':True})
        self.assertEqual(command['base'],'/maps/library/'+name+'/graph')
        self.assertIsNone(fresh.bridge({'id':command['id'],'ok':True}))
        job.join(1)
        self.assertEqual(result[0]['id'],command['id'])

    def test_restarted_mapper_waits_then_relocalizes_without_motion(self):
        self.start('save',{'name':'Once'})
        fresh = self.open()
        identity = fresh.selected_id
        self.parked.return_value='Waiting for fresh wheel speeds'
        fresh.bridge(None,'a'*32)
        self.assertTrue(fresh.awaiting_restore)
        self.assertTrue(fresh.blocked)
        self.parked.return_value=''
        fresh.next_attempt=0
        with patch.object(fresh,'run') as run:
            fresh.bridge(None,'a'*32)
            for _ in range(100):
                if run.called: break
                time.sleep(.002)
            run.assert_called_once_with('load',identity,None,None)
        fresh.operation_update(state='done')
        fresh.unverified=False
        fresh.map_restarted=Mock()
        fresh.next_attempt=time.monotonic()+1
        fresh.bridge(None,'b'*32)
        fresh.map_restarted.assert_called_once()
        self.assertTrue(fresh.blocked)


if __name__=='__main__':
    unittest.main()
