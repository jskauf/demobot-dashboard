"""Deterministic races in the supervisor's single occupancy recheck.

The local Node process runs the real planner. The camera, motor transport,
sensor snapshots and advancing clocks all come from the offline Sim fixture.
"""
import base64
import shutil
import unittest
from unittest.mock import patch
import zlib

from test_follow_service import Sim, GRID, service


def updated_grid(cell=None):
    grid = dict(GRID, id=2)
    if cell is not None:
        # One native square across the center of the straight stopping lane.
        raw = bytearray(GRID['width'] * GRID['height'])
        raw[50*GRID['width'] + 56] = cell
        grid['cells'] = base64.b64encode(zlib.compress(raw)).decode()
    return grid


class PacedSim(Sim):
    # Charge the configured period between decisions. A snapshot does not consume
    # an entire control cycle, so each test can supply its own worker latency.
    def snapshot(self, last_grid):
        self.i+=1
        return self.packet(last_grid)

    def wait(self, seconds):
        self.t+=round(1000*seconds)
        super().wait(seconds)


@unittest.skipUnless(shutil.which('node'), 'Local Node runtime required')
class GridRetryTests(unittest.TestCase):
    def setUp(self):
        self.s = s = PacedSim()
        for name, func in [('mono', lambda:s.t), ('wall', s.wall)]:
            clock = patch.object(service, name, func)
            clock.start()
            self.addCleanup(clock.stop)
        # The camera is delayed 35 ms. Require three post-enable exposures.
        self.trigger = 35 // service.FOLLOW_PERIOD_MS + 4
        self.revision = updated_grid()
        self.checks = []
        self.evaluations = []
        self.retries = []
        self.during_retry = lambda *_: None
        self.exchange = s.f._exchange
        s.f.latest_grid = self.latest
        s.f._exchange = self.inspect
        s.on_sample = self.snapshot
        self.assertEqual(s.start(), 200)
        self.assertEqual(s.beat(), 200)
        self.expires = s.f.session['expires']

    def latest(self, sensors):
        self.checks.append((self.s.i, sensors['mapping']['id']))
        return self.revision if self.s.i == self.trigger else None

    def snapshot(self, packet, previous):
        # The next real frame includes the revision even if the prior
        # one-shot recheck succeeded. It is never a replacement camera tick.
        if self.s.i > self.trigger and self.revision:
            rev = self.revision['id']
            packet['sensors']['mapping']['id'] = rev
            packet['grid'] = self.revision if rev != previous else None

    def inspect(self, worker, packet, timeout):
        reply = self.exchange(worker, packet, timeout)
        if packet.get('recheck'):
            self.retries.append((packet.copy(),reply.copy()))
            self.during_retry(worker, packet, reply)
        else:
            self.evaluations.append((packet.copy(), reply.copy()))
        return reply

    def decision(self):
        return self.evaluations[self.trigger-1]

    def at_dispatch(self):
        return [row for row in self.s.sent if row[0] == self.trigger]

    def event(self):
        return next(e for e in self.s.f.events if e.get('seq') == self.trigger)

    def assert_held(self):
        self.assertGreater(self.decision()[1]['v'], 0)
        self.assertEqual(len(self.at_dispatch()),1)
        _,_,cmd,_,_ = self.at_dispatch()[0]
        self.assertEqual((cmd['v'],cmd['w']),(0,0))
        self.assertEqual((self.event()['v'],self.event()['w']),(0,0))

    def test_identical_grid_retains_command_frame_and_original_deadline(self):
        s = self.s
        def delay(*_):
            s.t += 17
        self.during_retry = delay
        with patch.object(s,'read',wraps=s.read) as camera:
            s.run()
        self.assertEqual(camera.call_count, len(self.evaluations))
        self.assertEqual(len(self.retries),1)
        retry, replay = self.retries[0]
        self.assertTrue(replay['approved'])
        self.assertEqual((retry['seq'],retry['previous'],retry['ticket']),(self.trigger,1,9))
        self.assertNotIn('camera',retry)
        self.assertNotIn('radio',retry)
        packet, out = self.decision()
        self.assertGreater(out['v'],0)
        self.assertEqual(len(self.at_dispatch()),1)
        _,now,cmd,grid,ticket = self.at_dispatch()[0]
        self.assertEqual((cmd['v'],cmd['w']),(out['v'],out['w']))
        self.assertEqual((grid,ticket),(2,9))
        self.assertEqual(cmd['deadline_ms'],min(packet['mono']+out['remaining'],self.expires))
        self.assertGreater(cmd['deadline_ms'], now)
        self.assertEqual(self.event()['recheckedFrom'],1)
        self.assertEqual(self.event()['gridId'],2)
        self.assertEqual(self.event()['stamp'],packet['camera']['stamp'])
        self.assertEqual(self.event()['frame'],packet['camera']['frame'])
        self.assertEqual([p['camera']['frame'] for p,_ in self.evaluations],
                         list(range(1, len(self.evaluations)+1)))
        self.assertEqual([cmd['seq'] for _,_,cmd,_,_ in s.sent],list(range(1,len(s.sent)+1)))
        self.assertIn(self.trigger+1,s.moving())
        self.assertEqual(self.evaluations[self.trigger][1]['gridId'],2)

    def changed_cell(self, cell):
        self.revision = updated_grid(cell)
        self.s.run()
        self.assertEqual(len(self.retries),1)
        self.assertFalse(self.retries[0][1]['approved'])
        self.assert_held()
        self.assertTrue(self.event()['blocked'])
        self.assertFalse(any(i>=self.trigger for i in self.s.moving()))

    def test_new_wall_rejects_motion(self):
        self.changed_cell(100)

    def test_unknown_cell_rejects_motion(self):
        self.changed_cell(255)

    def test_invalidated_pose_or_scan_stops_without_recheck(self):
        self.revision = False
        self.s.run()
        self.assertIn((self.trigger,1), self.checks)
        self.assertFalse(self.retries)
        self.assert_held()
        self.assertTrue(self.event()['blocked'])

    def test_late_approval_cannot_extend_command_budget(self):
        def late(*_):
            packet,out = self.decision()
            self.s.t = packet['mono'] + out['remaining'] + 1
        self.during_retry = late
        self.s.run()
        self.assertTrue(self.retries[0][1]['approved'])
        self.assert_held()

    def test_supervision_expiry_during_recheck_never_sends_motion(self):
        self.trigger = 8
        def expire(*_):
            self.s.t = self.expires
        self.during_retry = expire
        self.s.run()
        self.assertEqual(len(self.retries),1)
        self.assertTrue(self.retries[0][1]['approved'])
        self.assertFalse(self.at_dispatch())
        self.assertIn('expired',self.s.f.status()['reason'])
        self.assertTrue(self.s.commands[-1][1].get('end_follow'))
        self.assertIsNone(self.s.token)

    def test_stop_during_recheck_wins_over_valid_reply(self):
        self.during_retry = lambda *_:self.s.f.stop('Operator stopped')
        self.s.run()
        self.assertTrue(self.retries[0][1]['approved'])
        self.assertFalse(self.at_dispatch())
        self.assertEqual(self.s.f.status()['reason'],'Operator stopped')
        self.assertTrue(self.s.commands[-1][1].get('end_follow'))
        self.assertFalse(self.s.f.status()['active'])

    def test_blur_during_recheck_invalidates_motion(self):
        self.during_retry = lambda *_:self.s.beat(False)
        self.s.run()
        self.assertTrue(self.retries[0][1]['approved'])
        self.assertFalse(self.at_dispatch())
        self.assertFalse(any(i>=self.trigger for i in self.s.moving()))
        brake = [cmd for i,cmd in self.s.commands if i==self.trigger]
        self.assertEqual([(c['v'], c['w']) for c in brake],[(0,0)])

    def test_second_map_race_brakes_without_a_second_retry(self):
        s = self.s
        def dispatch(cmd, revision, ticket):
            if s.i == self.trigger:
                code,ack = s.send(dict(cmd,v=0,w=0),revision,ticket)
                return code, dict(ack, held_for_grid=True)
            return s.send(cmd,revision,ticket)
        s.f.send = dispatch
        s.run()
        self.assertTrue(self.retries[0][1]['approved'])
        self.assertEqual(len(self.retries),1)
        self.assertEqual(self.checks.count((self.trigger,1)),1)
        self.assertEqual(self.at_dispatch()[0][3],2)
        self.assert_held()
        self.assertEqual(self.event()['reason'],'Rechecking new map')

    def test_planner_grant_is_consumed_by_first_check(self):
        # Simulate an accidental second recheck message, independently of
        # the supervisor's own one-attempt limit. It must fail closed.
        duplicate = []
        def retry(worker, packet, reply):
            another = dict(packet,grid=dict(GRID,id=3))
            duplicate.append(self.exchange(worker,another,.045))
        self.during_retry = retry
        self.s.run()
        self.assertTrue(self.retries[0][1]['approved'])
        self.assertEqual(len(duplicate),1)
        self.assertFalse(duplicate[0]['approved'])
        self.assertEqual(len(self.at_dispatch()),1)

    def test_retry_timeout_brakes_before_discard_then_resumes(self):
        real_select=service.select.select
        def delay(read,write,err,timeout):
            if timeout<=.045:
                return [],[],[]
            if timeout<.24:
                self.assert_held()
            return real_select(read,write,err,timeout)
        with patch.object(service.select,'select',delay):
            self.s.run()
        self.assert_held()
        self.assertTrue(self.event()['recheckLate'])
        self.assertIn(self.trigger+1,self.s.moving())
        self.assertEqual(len(self.checks),len(set(self.checks)))

    def test_stuck_recheck_cannot_reuse_approval_or_keep_lease(self):
        real_select=service.select.select
        def stuck(read,write,err,timeout):
            if timeout<.24:
                return [],[],[]
            return real_select(read,write,err,timeout)
        with patch.object(service.select,'select',stuck):
            self.s.run()
        self.assert_held()
        self.assertIsNone(self.s.token)
        self.assertEqual(self.s.f.status()['reason'],'Follow worker delayed')
        self.assertFalse(any(i>=self.trigger for i in self.s.moving()))

    def test_approval_too_late_for_this_tick_brakes_even_with_valid_lease(self):
        def late(*_):
            self.s.t+=48
        self.during_retry=late
        self.s.run()
        self.assertTrue(self.retries[0][1]['approved'])
        self.assertTrue(self.event()['recheckLate'])
        self.assert_held()
        self.assertIn(self.trigger+1,self.s.moving())

    def test_wrong_reply_sequence_revokes_lease(self):
        def corrupt(worker,packet,reply):
            reply['seq']+=1
        self.during_retry = corrupt
        self.s.run()
        self.assertEqual(len(self.retries),1)
        self.assertFalse(self.at_dispatch())
        self.assertFalse(self.s.f.status()['active'])
        self.assertTrue(self.s.commands[-1][1].get('end_follow'))
        self.assertIsNone(self.s.token)


if __name__ == '__main__':
    unittest.main()
