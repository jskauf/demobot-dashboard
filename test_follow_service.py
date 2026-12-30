"""Offline integration tests for the Pi supervisor and real stdin-only decision worker.

All observations, time, authorization, and acknowledgements are simulated.
There are no network calls, hardware APIs, or real motor threads.
"""
import base64
import importlib.util
import json
from pathlib import Path
import shutil
import threading
import unittest
from unittest.mock import patch
import zlib

ROOT = Path(__file__).resolve().parent
SPEC = importlib.util.spec_from_file_location('local_follow_service', ROOT / 'follow_service.py')
service = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(service)
LAYOUT = json.loads((ROOT / 'geometry.json').read_text())
GRID = dict(width=100, height=100, resolution=.04, origin=[-2, -2, 0],
            cells=base64.b64encode(zlib.compress(bytes(10000))).decode())
KEY = 'a' * 32


class Sim:
    def __init__(self):
        self.t = 30000
        self.i = 0
        self.arm = 'arm-A'
        self.token = None
        self.commands = []
        self.sent = []
        self.heartbeat = 0
        self.frames = True
        self.on_sample = lambda *_: None
        self.on_wait = lambda: None
        self.interlock = ''
        self.f = service.FollowService(ROOT, threading.RLock(), self.drive, self.send,
                                       self.snapshot, lambda: self.interlock, self)
        self.closed = False

    def wall(self):
        return self.t + 1700000000000

    def drive(self, path, cmd):
        if path == '/status':
            return 200, dict(armed=True, online=True, follow_capable=True, level=1, driver=None,
                             web_arm_session=self.arm, rpm=[0, 0], rpm_stamp_ms=self.wall()-20)
        assert path == '/cmd'
        self.commands.append((self.i, cmd.copy()))
        if cmd['arm_session'] != self.arm:
            return 200, dict(mine=False)
        if cmd.get('start_follow'):
            assert not cmd['v'] and not cmd['w'] and cmd['seq'] == 0
            self.token = cmd['follow']
        mine = self.token == cmd['follow']
        if mine and cmd.get('end_follow'):
            self.token = None
        return 200, dict(mine=mine, rpm=[0, 0], rpm_stamp_ms=self.wall()-20)

    def send(self, cmd, grid, ticket):
        self.sent.append((self.i, self.t, cmd.copy(), grid, ticket))
        return self.drive('/cmd', cmd)

    def start(self, key=KEY):
        with patch.object(service.threading, 'Thread') as thread:
            result = self.f.request('start', dict(key=key, id='testowner', arm=self.arm,
                                                   spacing=13, height=80))
            if result[0] == 200:
                self.worker = thread.call_args.kwargs
                self.f.session['closed'] = self
        return result[0]

    def beat(self, focused=True, **overrides):
        self.heartbeat += 1
        data = dict(key=KEY, beat=self.heartbeat, focused=focused, sent=self.wall())
        data.update(overrides)
        return self.f.request('beat', data)[0]

    def run(self):
        self.worker['target'](*self.worker['args'])

    # Event-compatible scheduler for deterministic races and timeouts.
    def set(self):
        self.closed = True

    def is_set(self):
        return self.closed

    def wait(self, _):
        self.on_wait()
        if self.i >= 22:
            self.f.stop('End simulation')

    def enable(self, active):
        self.enabled = active

    def read(self):
        if not self.frames:
            return None, 'unavailable'
        return dict(frame=self.i, stamp=self.wall()-35, boxes=[[.39,.1,.61,.89,.95]],reid=['AQEB'*170+'AQE=']), 'boxes'

    def snapshot(self, last_grid):
        self.i += 1
        self.t += 50
        if self.i > 25:
            raise TimeoutError('Simulation exceeded deadline')
        return self.packet(last_grid)

    def packet(self, last_grid):
        wall = self.wall()
        block = (self.t - 25) // 200
        rows = [[200*b+a, a, b, 270+a, None] for b in range(block-11, block+1) for a in (1,2)]
        radio = dict(epoch='radio-A', now=self.t, cursor=block*2, reset=False,
                     link_generation=1, link_since={1:0,2:0}, online=[1,2],
                     latest={1:rows[-2], 2:rows[-1]}, rows=rows)
        sensors = dict(clock_ms=wall, ros=dict(online=True), ultrasonic_stop='',
                       drive=self.drive('/status', None)[1],
                       mapping=dict(pose=[0,0,0], odom_pose=[0,0,0], id=1,
                                    wheels_online=True, pose_stamp_ms=wall-60,
                                    pose_received_ms=wall-45, odom_stamp_ms=wall-60,
                                    wheel_sample_id=self.i, reset=dict(ticket=9,pending=False)),
                       lidar=dict(id=self.i, stamp=(wall-90)/1000,
                                  points=[[a,4,47] for a in range(6,355)] +
                                         [[(a+d)%360,2.52,47] for a in (-3,3) for d in (-.8,-.4,0,.4,.8)]))
        packet = dict(sensors=sensors, radio=radio, layout=LAYOUT,
                      grid=dict(GRID,id=1) if last_grid != 1 else None)
        self.on_sample(packet, last_grid)
        return packet

    def moving(self):
        return [i for i, _, cmd, _, _ in self.sent if cmd['v'] or cmd['w']]


@unittest.skipUnless(shutil.which('node'), 'Local Node runtime required')
class TestFollowService(unittest.TestCase):
    def setUp(self):
        s = self.s = Sim()
        for name, func in [('mono',lambda:s.t), ('wall',s.wall)]:
            clock = patch.object(service, name, func)
            clock.start()
            self.addCleanup(clock.stop)
        self.assertEqual(s.start(),200)

    def test_expiry_drains_worker_and_revokes_drive(self):
        s = self.s
        self.assertEqual(s.beat(),200)
        expires = s.f.session['expires']
        s.run()
        self.assertTrue(s.moving(), s.f.status(True))
        self.assertTrue(all(now < cmd['deadline_ms'] <= expires
                            for _, now, cmd, _, _ in s.sent if cmd['v'] or cmd['w']))
        self.assertIn('expired',s.f.status()['reason'])
        self.assertTrue(s.commands[-1][1].get('end_follow'))
        self.assertIsNone(s.token)
        self.assertFalse(s.enabled)

    def test_pause_trace_retains_first_cause_until_motion_resumes(self):
        s = self.s
        s.beat()
        def simulate(packet, last):
            if s.i==4:
                packet['radio']['rows']=[]
            s.frames = s.i not in (4,5)
        s.on_sample=simulate
        s.run()
        decisions={e['seq']:e for e in s.f.events if 'seq' in e}
        trigger=decisions[4]['reason']
        self.assertIn('tag reading',trigger)
        self.assertEqual(decisions[5]['holdTrigger'],trigger)
        self.assertNotEqual(decisions[5]['reason'],trigger)
        self.assertFalse(decisions[5]['v'] or decisions[5]['w'])
        resumed=next(i for i in s.moving() if i>5)
        self.assertIsNone(decisions[resumed]['holdTrigger'])

    def test_stale_and_duplicate_supervision_do_not_extend_time(self):
        s = self.s
        self.assertEqual(s.beat(),200)
        e = s.f.session['expires']
        s.t += 80
        for fields in (dict(beat=1), dict(key='b'*32), dict(sent=s.wall()-351),
                       dict(sent=s.wall()+151), dict(sent=float('nan')), dict(focused=1)):
            self.assertEqual(s.beat(**fields),409)
            self.assertEqual(s.f.session['expires'],e)
        s.t = e
        self.assertEqual(s.beat(),409)
        self.assertTrue(s.closed)
        self.assertIsNone(s.token)

    def test_blur_discards_inflight_decision_and_requires_new_images(self):
        s = self.s
        s.beat()
        def snapshot(packet, last):
            if s.i == 4:
                s.beat(False)
            if s.i == 6:
                s.frames = False
                s.beat(True)
            if s.i == 9:
                s.frames = True
                s.beat(True)
        s.on_sample = snapshot
        s.run()
        self.assertIn(3,s.moving())
        self.assertFalse(set(range(4,10)) & set(s.moving()),s.moving())
        self.assertTrue(any(i>=10 for i in s.moving()),s.f.status())
        self.assertIn((4,0,0),[(i,cmd['v'],cmd['w']) for i,cmd in s.commands])
        seq = [cmd['seq'] for _,cmd in s.commands if not cmd.get('end_follow')]
        self.assertEqual(seq,sorted(set(seq)))

    def test_stop_during_inference_cannot_revive_replaced_session(self):
        s = self.s
        old = s.f.session
        s.beat()
        starts = []
        def snapshot(packet, last):
            if s.i == 4:
                s.f.request('stop',dict(key=KEY))
                s.arm = 'arm-B'
                starts.append(s.start())
                starts.append(s.start('b'*32))
        s.on_sample = snapshot
        s.run()
        self.assertEqual(starts,[409,200])
        # A clean identity first becomes eligible on frame three.
        self.assertEqual(s.moving(),[3])
        self.assertNotEqual(old['token'],s.token)
        self.assertEqual(s.f.session['arm'],'arm-B')
        self.assertTrue(s.f.status()['active'])
        self.assertEqual(s.beat(),409)
        s.f.stop()
        self.assertIsNone(s.token)

    def test_drive_rejects_handoff_and_worker_exits(self):
        s = self.s
        s.beat()
        def snapshot(packet, last):
            if s.i == 4:
                s.arm='arm-B'
                s.token=None
        s.on_sample = snapshot
        s.run()
        self.assertIn('authority',s.f.status()['reason'])
        self.assertFalse(s.f.status()['active'])
        self.assertEqual(s.i,4)
        self.assertTrue(s.commands[-1][1].get('end_follow'))

    def test_stale_decision_brakes_before_dispatch(self):
        s = self.s
        s.beat()
        def delayed(packet,last):
            if s.i == 4:
                s.t += 110
        s.on_sample = delayed
        s.run()
        self.assertIn(3,s.moving())
        self.assertNotIn(4,s.moving())
        self.assertTrue(any(i==4 and (cmd['v'],cmd['w'])==(0,0) for i,_,cmd,_,_ in s.sent))

    def test_revision_waits_for_matching_grid_and_replans(self):
        s = self.s
        s.beat()
        def revision(packet, last):
            if s.i >= 4:
                packet['sensors']['mapping']['id'] = 2
                packet['grid'] = dict(GRID,id=2) if s.i==5 else None
        s.on_sample = revision
        s.run()
        self.assertIn(3,s.moving())
        self.assertNotIn(4,s.moving())
        self.assertTrue(any(i>4 for i in s.moving()),s.f.status())
        self.assertTrue(all(gid==(1 if i<4 else 2) and ticket==9
                            for i,_,cmd,gid,ticket in s.sent if cmd['v'] or cmd['w']))

    def test_reset_ticket_change_cannot_reuse_old_plan(self):
        s = self.s
        s.beat()
        def reset(packet, last):
            if s.i >= 4:
                packet['sensors']['mapping']['reset']['ticket'] += 1
        s.on_sample = reset
        s.run()
        self.assertIn(3,s.moving())
        self.assertFalse(any(i>=4 for i in s.moving()))
        self.assertTrue(s.closed)
        self.assertTrue(s.commands[-1][1]['end_follow'])

    def test_clock_failure_cancels_motion(self):
        s = self.s
        s.beat()
        def rewind(packet,last):
            if s.i == 3:
                s.t -= 100
        s.on_sample = rewind
        s.run()
        self.assertTrue(s.closed)
        self.assertFalse(any(i>=4 for i in s.moving()))
        self.assertIsNone(s.token)

    def test_fresh_camera_cannot_renew_stale_radio(self):
        s = self.s
        s.beat()
        def stale(packet,last):
            if s.i >= 4:
                for row in packet['radio']['rows']:
                    row[0] -= 800
        s.on_sample = stale
        s.run()
        self.assertIn(3,s.moving())
        self.assertFalse(any(i>=4 for i in s.moving()),s.moving())

    def test_live_tag_never_extends_lost_camera_beyond_deadline(self):
        s = self.s
        s.beat()
        def camera_loss(packet, last):
            if s.i % 4 == 0:
                s.beat()
            if s.i >= 4:
                s.frames = False
        s.on_sample = camera_loss
        s.run()
        self.assertIn(3, s.moving())
        self.assertLess(max(s.moving()), 11)
        self.assertTrue(all(cmd['w']==0 for i,_,cmd,_,_ in s.sent if i>=4))
        self.assertGreater(len(s.sent), 16)

    def test_close_tag_inhibits_motion_but_updates_bearing(self):
        s = self.s
        s.beat()
        def close(packet, last):
            for row in packet['radio']['rows']:
                row[3] = 117
            packet['sensors']['lidar']['points'] = (
                [[a,4,47] for a in range(11,350)] +
                [[(a+d)%360,.80,47] for a in (-7,7) for d in (-2,-1,0,1,2)])
        s.on_sample = close
        def passing():
            x = .5 - .015*s.i
            return dict(frame=s.i, stamp=s.wall()-35, boxes=[[x-.11,.1,x+.11,.89,.95]],reid=['AQEB'*170+'AQE=']), 'boxes'
        s.read = passing
        s.run()
        self.assertEqual(s.moving(), [])
        tracks = [e['target'] for e in s.f.events if e.get('target') and e.get('blocked')]
        self.assertGreaterEqual(len(tracks),3)
        self.assertGreater(tracks[-1]['y'], tracks[0]['y'])
        self.assertLess(tracks[-1]['meters'],.95)

    def test_new_obstacle_revokes_approach_before_next_step(self):
        s = self.s
        s.beat()
        def obstacle(packet,last):
            if s.i>=4:
                packet['sensors']['lidar']['points'].append([0,.30,50])
        s.on_sample = obstacle
        s.run()
        self.assertIn(3,s.moving())
        self.assertFalse(any(i>=4 for i in s.moving()))
        self.assertTrue(any('blocked' in e['reason'] and e['blocked'] for e in s.f.events))

    def test_frozen_full_radio_packet_ages_out(self):
        s = self.s
        s.beat()
        frozen = []
        def freeze(packet, last):
            if s.i % 4 == 0:
                s.beat()
            if s.i == 3:
                frozen.append(packet['radio'])
            if s.i >= 4:
                packet['radio'] = frozen[0]
        s.on_sample = freeze
        s.run()
        self.assertIn(3, s.moving())
        self.assertLess(max(s.moving()),11)
        self.assertGreater(len(s.sent),16)
        self.assertTrue(any('no fresh tag' in e['reason'] for e in s.f.events))

    def test_brake_timeout_reports_unconfirmed_and_revokes_session(self):
        s = self.s
        s.beat()
        s.f.drive = lambda *_: (503, {'error':'timeout'})
        code, status = s.f.request('stop', dict(key=KEY))
        self.assertEqual(code, 200)
        self.assertFalse(status['active'])
        self.assertFalse(status['brakeAck'])
        self.assertIn('brake unconfirmed', status['reason'])
        self.assertFalse(s.f.events[-1]['ack'])
        self.assertTrue(s.closed)
        self.assertFalse(s.enabled)
        self.assertEqual(s.beat(),409)

    def test_failed_blur_ack_revokes_instead_of_resuming(self):
        s = self.s
        s.beat()
        def reject_pause(path, cmd):
            if cmd.get('end_follow'):
                return s.drive(path,cmd)
            return 200, dict(mine=False)
        s.f.drive = reject_pause
        self.assertEqual(s.beat(False),409)
        self.assertIn('Pause unconfirmed',s.f.status()['reason'])
        self.assertTrue(s.f.status()['brakeAck'])
        self.assertIsNone(s.token)
        self.assertEqual(s.beat(True),409)

    def test_stale_stop_does_not_claim_someone_elses_session(self):
        s = self.s
        token = s.token
        self.assertEqual(s.f.request('stop', dict(key='b'*32))[0],409)
        self.assertEqual(s.token, token)
        self.assertTrue(s.f.status()['active'])
        self.assertEqual(s.beat(),200)

    def test_revision_racing_dispatch_logs_the_applied_hold(self):
        s = self.s
        s.beat()
        def late_revision(cmd, grid, ticket):
            if s.i == 4 and cmd['v'] > 0:
                code,ack = s.send(dict(cmd,v=0,w=0), grid, ticket)
                return code, dict(ack, held_for_grid=True)
            return s.send(cmd, grid, ticket)
        s.f.send = late_revision
        s.run()
        self.assertIn(3,s.moving())
        self.assertNotIn(4,s.moving())
        self.assertIn(5,s.moving())
        held = next(e for e in s.f.events if e.get('seq')==4)
        self.assertEqual((held['v'],held['w']), (0,0))
        self.assertEqual(held['reason'],'Rechecking new map')
        self.assertEqual(held['dispatchHold'],'grid')
        self.assertEqual(held['cameraAgeMs'],35)
        self.assertAlmostEqual(held['scanAgeMs'],90)
        self.assertEqual(held['leaseMs'],0)
        self.assertIn('recoveryCause',held)
        self.assertTrue(held['ack'])

    def test_supervisor_rechecks_interlock_after_decision(self):
        s = self.s
        s.beat()
        def interrupt(packet, last):
            if s.i==4:
                s.interlock='Ultrasonic stop'
        s.on_sample = interrupt
        s.run()
        self.assertIn(3, s.moving())
        self.assertFalse(any(i>=4 for i in s.moving()))
        self.assertEqual(s.f.status()['reason'],s.interlock)
        self.assertIsNone(s.token)

    def test_travelling_pose_updates_are_continuous_across_grid_revisions(self):
        s = self.s
        s.beat()
        def moving(packet, last):
            if s.i % 4 == 0:
                s.beat()
            d = packet['sensors']
            revision = 1 + s.i//5
            d['mapping'].update(id=revision, pose=[s.i*.007,0,0], odom_pose=[s.i*.007,0,0])
            if s.i>=4:
                d['drive']['rpm'] = [15,15]
            packet['grid'] = dict(GRID,id=revision) if last!=revision else None
        s.on_sample = moving
        s.run()
        self.assertEqual(s.moving(), list(range(3,23)))
        for i, now, cmd, grid, ticket in s.sent:
            self.assertEqual(grid, 1+i//5)
            self.assertEqual(ticket, 9)
            self.assertGreater(cmd['deadline_ms'], now)
            self.assertLessEqual(cmd['v']+.6*abs(cmd['w']), .520000001)


if __name__ == '__main__':
    unittest.main()
