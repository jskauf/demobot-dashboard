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
                                  (d.live_floor, 'invalidate', d.invalidate_decision),
                                  (d.live_floor, 'current', None)):
            mocked = patch.object(obj, field, value)
            mocked.start()
            self.addCleanup(mocked.stop)
        return d

    def header(self):
        return slot.HEADER.unpack(os.pread(self.region.reader, slot.HEADER.size, 0))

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

    def test_expiring_sonar_limits_publication(self):
        d = self.dashboard()
        i, _, reading = d.samples['ultrasonic_2']
        deadline = time.monotonic() + .015
        d.samples['ultrasonic_2'] = i, deadline - d.SONAR_MAX_AGE, reading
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
