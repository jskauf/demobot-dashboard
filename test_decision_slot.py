"""Exercise the private waypoint channel without any real robot hardware."""
import json
import os
from pathlib import Path
import threading
import time
import unittest
from unittest.mock import patch
import zlib

import decision_slot as slot
import test_control_latency
import test_onboard


@unittest.skipUnless(hasattr(os, 'memfd_create'), 'Linux anonymous file descriptors')
class SharedDecisions(unittest.TestCase):
    def setUp(self):
        self.region = slot.DecisionSlot()
        self.addCleanup(self.region.close)

    def dashboard(self):
        fixture = test_control_latency.DecisionInputs()
        fixture.setUp()
        self.addCleanup(fixture.doCleanups)
        d = fixture.d
        for obj, field, value in ((d.routes, 'decision_slot', self.region),
                                  (d.live_floor, 'publication_lock', d.lock),
                                  (d.live_floor, 'invalidate', lambda: d.invalidate_decision('floor')),
                                  (d.live_floor, 'current', None)):
            mocked = patch.object(obj, field, value)
            mocked.start()
            self.addCleanup(mocked.stop)
        return d

    def header(self):
        return slot.HEADER.unpack(os.pread(self.region.reader, slot.HEADER.size, 0))

    def feedback(self):
        h = os.pread(self.region.reader, slot.HEADER.size, slot.DRIVE_OFFSET)
        seq, size, crc, start, expiry = slot.HEADER.unpack(h)
        self.assertTrue(seq)
        body = os.pread(self.region.reader, size, slot.DRIVE_OFFSET + slot.HEADER.size)
        self.assertEqual(zlib.crc32(body), crc)
        self.assertEqual(expiry - start, 1_100_000)
        return json.loads(body)

    def test_feedback_changes_without_rebuilding_or_extending_base(self):
        d = self.dashboard()
        with patch.object(d.routes, 'proc', object()), patch.object(d.routes, 'cancelled', False), \
                patch.object(d.routes, 'state', {}):
            d.record('drive_status', dict(armed=True))
            self.assertTrue(self.region.prepare(d))
            before = self.header()
            d.record('drive_status', dict(armed=False, estop=True))
            self.assertEqual(self.header(), before)
            self.assertFalse(self.region.wake.is_set())
            self.assertEqual(self.feedback(), dict(ticket=2,drive=dict(armed=False,estop=True)))
            self.assertEqual(self.region.metrics()['slotDriveWrites'], 2)
            self.assertEqual(self.region.metrics()['slotBuilds'], 1)
            # The ordinary socket path always sends its own complete snapshot.
            normal = json.loads(slot.snapshot_reply(d,None)[1])
            self.assertTrue(normal['drive']['estop'])
            self.assertNotIn('_driveBlock', normal)
            d.invalidate_decision()
            self.assertEqual(self.header()[0], 0)
            self.assertEqual(self.region.buffer[slot.DRIVE_OFFSET:slot.DRIVE_OFFSET+4], slot.INVALID)
            self.assertFalse(self.region.split_drive)

    def test_sonar_independent_updates_expire_at_oldest_reading_and_stop_invalidates(self):
        d = self.dashboard()
        with patch.object(d.routes,'proc',object()), patch.object(d.routes,'cancelled',False), patch.object(d.routes,'state',{}):
            for ch in d.channels:
                d.record(f'ultrasonic_{ch}', dict(state='live',meters=.4))
            self.assertTrue(self.region.prepare(d))
            before = self.header()
            d.record('ultrasonic_3', dict(state='live', meters=.05))
            self.assertEqual(before, self.header())
            self.assertFalse(self.region.wake.is_set())
            off = slot.SONAR_OFFSET
            seq,size,crc,_,expiry = slot.HEADER.unpack_from(self.region.buffer,off)
            self.assertTrue(seq)
            self.assertEqual(expiry, int((d.samples['ultrasonic_0'][1] + slot.SONAR_MAX_AGE)*1e6))
            raw = os.pread(self.region.reader, size, off + slot.HEADER.size)
            self.assertEqual(zlib.crc32(raw), crc)
            normal = json.loads(slot.snapshot_reply(d,None)[1])
            self.assertNotIn('_sonarBlock', normal)
            self.assertEqual(json.loads(raw), dict(ticket=2, ultrasonic=normal['ultrasonic']))
            self.assertEqual(normal['ultrasonic']['3']['meters'], .05)
            d.record('ultrasonic_stop', 'blocked')
            self.assertEqual(self.header()[0], 0)
            self.assertFalse(self.region.split_sonar)
            self.assertEqual(self.region.buffer[off:off+4], slot.INVALID)
            self.assertTrue(self.region.prepare(d))
            _,_,reading = d.samples['ultrasonic_0']
            d.samples['ultrasonic_0'] = (3, time.monotonic()-2, reading)
            d.record('ultrasonic_2', dict(state='live', meters=.42))
            self.assertFalse(self.region.split_sonar)
            self.assertEqual(self.header()[0], 0)

    def test_invalid_drive_cannot_leave_a_previous_publication_live(self):
        d = self.dashboard()
        with patch.object(d.routes,'proc',object()), patch.object(d.routes,'cancelled',False), \
                patch.object(d.routes,'state',{}):
            for bad in (None, dict(big='x'*slot.DRIVE_LIMIT), dict(speed=float('nan'))):
                d.record('drive_status', dict(armed=True))
                self.assertTrue(self.region.prepare(d))
                d.record('drive_status', bad)
                self.assertEqual(self.header()[0], 0)
                self.assertFalse(self.region.split_drive)
                self.assertTrue(self.region.wake.is_set())

    def test_feedback_during_encode_does_not_discard_current_sensors(self):
        d = self.dashboard()
        original = slot.snapshot_reply
        def update(*args):
            result = original(*args)
            d.record('drive_status', dict(armed=False))
            return result
        with patch.object(d.routes,'proc',object()), patch.object(d.routes,'cancelled',False), \
                patch.object(d.routes,'state',{}), patch.object(slot,'snapshot_reply',update):
            d.record('drive_status', dict(armed=True))
            self.assertTrue(self.region.prepare(d))
            self.assertFalse(self.feedback()['drive']['armed'])
            self.assertFalse(self.region.wake.is_set())
            self.assertEqual(self.region.metrics()['slotSuperseded'], 0)

    def test_read_only_and_exact_input_invalidation(self):
        d = self.dashboard()
        with self.assertRaises(OSError):
            os.pwrite(self.region.reader, b'x', 0)
        for key in ('lidar','drive_status','map_pose','map','ros','ultrasonic_2','ultrasonic_stop','floor'):
            self.assertTrue(self.region.prepare(d))
            seq, size, crc, start, expiry = self.header()
            self.assertGreater(seq, 0)
            self.assertLessEqual(expiry - start, 25000)
            body = os.pread(self.region.reader, size, slot.HEADER.size)
            self.assertEqual(zlib.crc32(body), crc)
            self.assertEqual(json.loads(body)['lidar']['points'],d.samples['lidar'][2]['points'])
            if key == 'floor':
                d.live_floor.publish(None)
            else:
                d.record(key, d.samples[key][2] if key in d.samples else '')
            self.assertEqual(self.header()[0], 0)

    def test_every_decision_input_requests_a_refresh_without_another_pose(self):
        d = self.dashboard()
        with patch.object(d.routes, 'proc', object()), patch.object(d.routes, 'cancelled', False), \
                patch.object(d.routes, 'state', {}):
            for key in ('map_pose','drive_status','ultrasonic_2','ultrasonic_stop','ros',
                        'trajectory','map','lidar','floor'):
                if key == 'floor':
                    d.live_floor.publish(None)
                else:
                    d.record(key, d.samples[key][2] if key in d.samples else '')
                self.assertTrue(self.region.wake.is_set(), key)
                self.assertEqual(self.header()[0], 0)
                expected = 'ultrasonic' if key == 'ultrasonic_2' else key
                self.assertEqual(self.region.buffer[4:slot.HEADER.size], slot.REASONS[expected])
                self.assertTrue(self.region.prepare(d))
                self.assertFalse(self.region.wake.is_set())
            before = self.header()
            d.record('cpu', 44)
            self.assertEqual(self.header(), before)
            self.assertFalse(self.region.wake.is_set())
            with d.lock:
                d.invalidate_decision()
            self.assertFalse(self.region.wake.is_set())
            self.assertEqual(self.header()[0], 0)

    def test_no_preparation_for_parked_cancelled_or_voice(self):
        d = self.dashboard()
        for proc, cancelled, state in ((None,False,{}), (object(),True,{}),
                                        (object(),False,dict(voiceMove=True))):
            with patch.object(d.routes, 'proc', proc), patch.object(d.routes, 'cancelled', cancelled), \
                    patch.object(d.routes, 'state', state):
                self.assertTrue(self.region.prepare(d))
                d.record('drive_status',dict(armed=False))
                self.assertEqual(self.header()[0], 0)
                self.assertFalse(self.region.wake.is_set())

    def test_update_while_encoding_is_rebuilt_without_waiting_for_pose(self):
        d = self.dashboard()
        original = slot.snapshot_reply
        first = threading.Event()
        release = threading.Event()
        rebuilt = threading.Event()
        def snapshot(*args):
            body = original(*args)
            if not first.is_set():
                first.set()
                release.wait(1)
            return body
        prepare = self.region.prepare
        def publish(*args):
            if prepare(*args):
                rebuilt.set()
        with patch.object(d.routes, 'proc', object()), patch.object(d.routes,'cancelled',False), \
                patch.object(d.routes, 'state', {}), patch.object(d,'stop_event',threading.Event()), \
                patch.object(slot,'snapshot_reply',snapshot), patch.object(self.region,'prepare',publish):
            worker = threading.Thread(target=self.region.run,args=(d,),daemon=True)
            worker.start()
            try:
                d.record('drive_status',dict(armed=True))
                self.assertTrue(first.wait(1))
                d.record('ultrasonic_2',dict(state='live',meters=.08))
                d.record('drive_status',dict(armed=False))
                self.assertEqual(self.header()[0],0)
                release.set()
                self.assertTrue(rebuilt.wait(1))
                seq, size, crc, _, _ = self.header()
                body = os.pread(self.region.reader,size,slot.HEADER.size)
                self.assertTrue(seq)
                self.assertEqual(zlib.crc32(body),crc)
                value = json.loads(body)
                self.assertIsNone(value['drive'])
                self.assertEqual(value['_driveBlock'], 1)
                self.assertFalse(self.feedback()['drive']['armed'])
                self.assertEqual(value['ultrasonic']['2']['meters'], .08)
            finally:
                release.set()
                d.stop_event.set()
                self.region.wake.set()
                worker.join(1)
                self.assertFalse(worker.is_alive())

    def test_renewal_keeps_current_block_until_commit_and_uses_new_sequence(self):
        d = self.dashboard()
        self.assertTrue(self.region.prepare(d))
        before = self.header()
        old = os.pread(self.region.reader, before[1], slot.HEADER.size)
        original = slot.snapshot_reply
        def during(*args):
            result = original(*args)
            self.assertEqual(before, self.header())
            self.assertEqual(old, os.pread(self.region.reader, before[1], slot.HEADER.size))
            return result
        with patch.object(slot, 'snapshot_reply', during):
            self.assertTrue(self.region.prepare(d))
        after = self.header()
        self.assertNotEqual(before[0], after[0])
        self.assertEqual(after[-1]-after[-2], slot.LIFETIME_US)
        self.assertEqual(after[-1]-self.region.renew_at, slot.RENEW_LEAD_US)
        self.assertEqual(after[2], zlib.crc32(os.pread(self.region.reader, after[1], slot.HEADER.size)))

    def test_failed_renewal_cannot_refresh_expiry_or_republish_after_reset(self):
        d = self.dashboard()
        self.assertTrue(self.region.prepare(d))
        old = self.header()
        with patch.object(slot, 'snapshot_reply', return_value=({}, b'')):
            self.assertFalse(self.region.prepare(d))
        self.assertEqual(self.header(), old)
        self.assertEqual(self.region.renew_at, 0)
        original = slot.snapshot_reply
        def reset(*args):
            body = original(*args)
            with d.lock:
                d.invalidate_decision()
                d.map_reset.update(pending=True, ticket=3)
            self.assertEqual(self.header()[0], 0)
            return body
        with patch.object(slot, 'snapshot_reply', reset):
            self.assertFalse(self.region.prepare(d))
        self.assertEqual(self.header()[0], 0)

    def test_pending_cleared_during_encode_never_publishes(self):
        d = self.dashboard()
        original = slot.snapshot_reply
        def complete(*args):
            body = original(*args)
            with d.lock:
                d.map_reset['pending'] = False
            return body
        d.map_reset['pending'] = True
        with patch.object(slot, 'snapshot_reply', complete):
            self.assertFalse(self.region.prepare(d))
        self.assertEqual(self.header()[0], 0)
        self.assertFalse(d.map_reset['pending'])
        self.assertTrue(self.region.prepare(d))

    def test_slow_renewal_does_not_restart_expired_data(self):
        d = self.dashboard()
        self.assertTrue(self.region.prepare(d))
        old = self.header()
        start = old[-1] - 1000
        with patch.object(slot, 'time') as clock:
            clock.monotonic_ns.side_effect = [start*1000, (start+slot.LIFETIME_US+1)*1000]
            self.assertFalse(self.region.prepare(d))
        self.assertEqual(self.header(), old)
        self.assertEqual(self.region.renew_at, 0)
        self.assertEqual(self.region.superseded, 1)

    def test_quiet_window_renews_only_for_an_active_route(self):
        d = self.dashboard()
        renewed = threading.Event()
        original = self.region.prepare
        def observe(*args):
            result = original(*args)
            if result and self.region.renewals:
                renewed.set()
            return result
        with patch.object(d.routes,'proc',object()), patch.object(d.routes,'cancelled',False), \
             patch.object(d.routes,'state',{}), patch.object(d,'stop_event',threading.Event()), \
             patch.object(self.region,'prepare',observe):
            worker = threading.Thread(target=self.region.run, args=(d,), daemon=True)
            worker.start()
            try:
                d.record('drive_status', dict(armed=True))
                self.assertTrue(renewed.wait(1))
                self.assertGreaterEqual(self.region.published, 2)
                self.assertEqual(self.region.drive_patches, 1)
                with d.lock:
                    d.routes.cancelled = True
                    d.invalidate_decision()
                self.region.wake.set()
                time.sleep(.06)
                self.assertEqual(self.header()[0], 0)
            finally:
                d.stop_event.set()
                self.region.wake.set()
                worker.join(1)

    def test_expiring_sonar_limits_publication(self):
        d = self.dashboard()
        i, _, reading = d.samples['ultrasonic_2']
        deadline = time.monotonic() + .015
        d.samples['ultrasonic_2'] = i, deadline - d.SONAR_MAX_AGE, reading
        self.assertTrue(self.region.prepare(d))
        self.assertLessEqual(self.header()[-1], int(deadline*1e6)+1)
        self.assertEqual(self.region.renew_at, 0)
        self.assertTrue(self.region.prepare(d))
        self.assertLessEqual(self.header()[-1], int(deadline*1e6)+1)

    def test_racing_input_reset_and_slow_writer(self):
        d = self.dashboard()
        original = slot.snapshot_reply
        def race(*args):
            reply = original(*args)
            d.record('drive_status',dict(armed=False))
            return reply
        with patch.object(slot, 'snapshot_reply', race):
            self.assertFalse(self.region.prepare(d))
        self.assertEqual(self.header()[0],0)
        with patch.object(slot, 'LIFETIME_US', 1):
            self.assertFalse(self.region.prepare(d))
        self.assertEqual(self.header()[0],0)
        d.map_reset['pending'] = True
        self.assertFalse(self.region.prepare(d))
        self.assertIsNone(slot.profile.expires_us)

    def test_private_node_runner_handoff_and_socket_fallback(self):
        # Fake motors and synthetic geometry. The real runner inherits the
        # read-only descriptor and still sends commands through the dispatcher.
        f = test_onboard.LocalRunner()
        f.setUp()
        self.addCleanup(f.doCleanups)
        f.service.decision_slot = self.region
        def measurement():
            data = f.telemetry()
            data['lidar']['count'] = len(data['lidar']['points'])
            return data
        f.d.telemetry = measurement
        stop = threading.Event()
        def produce():
            while not stop.wait(.010):
                self.region.prepare(f.d)
        worker = threading.Thread(target=produce,daemon=True)
        worker.start()
        try:
            request = dict(id='abcdefgh',pin='sim-pin',level=0,loopToStart=False,
                           startPose=[0,0,0],goals=[[.6096,0]])
            code, _ = f.service.start(request, lambda *_:(200,f.drive()))
            self.assertEqual(code,200)
            f.wait_for(lambda: len(f.commands)>=6)
        finally:
            stop.set()
            worker.join(1)
        with f.d.lock:
            self.region.invalidate()
        n = len(f.commands)
        f.wait_for(lambda: len(f.commands)>=n+4)
        f.shutdown()
        lines = (Path.home()/'.cache/demobot-routes/route-0.jsonl').read_text().splitlines()
        samples = [json.loads(line)[0] for line in lines]
        shared = [a for a in samples if a.get('sharedSnapshot') and 'commandAckUs' in a]
        self.assertTrue(shared)
        self.assertTrue(all(0 <= a['sharedAgeUs'] < 25000 for a in shared))
        self.assertTrue(any(a.get('sharedSnapshot') is False and 'snapshotReplyUs' in a
                            and a['seq'] > shared[-1]['seq'] for a in samples))
        self.assertEqual(f.commands[-1],(0,0))
