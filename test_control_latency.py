"""Sensor equivalence and framing. No camera, GPIO or live drive."""
from collections import deque
from contextlib import ExitStack
import json
import socket
import threading
import time
import unittest
from unittest.mock import patch

from control_bus import HEADER, FramedReader
from control_timing import CpuLoad
from onboard import snapshot_reply, _telemetry_reply
from test_onboard import load_modules


def packet(blob):
    meta=b'{"op":"snapshot"}'
    return HEADER.pack(len(meta),len(blob))+meta+blob


class Framing(unittest.TestCase):
    def setUp(self):
        self.a,self.b=socket.socketpair()
        self.addCleanup(self.a.close)
        self.addCleanup(self.b.close)
        self.reader=FramedReader()

    def read(self):
        return self.reader.read(self.b,time.monotonic()+.4,32000)

    def test_coalesced_requests(self):
        self.a.sendall(packet(b'')+packet(b'next'))
        self.assertEqual(self.read(),({'op':'snapshot'},b''))
        self.assertLessEqual(self.reader.wait_us,self.reader.first_us)
        buffered = bool(self.reader.pending)
        self.assertEqual(self.read(),({'op':'snapshot'},b'next'))
        if buffered:
            self.assertIsNone(self.reader.wait_us)

    def test_fragmented_request(self):
        payload=b'x'*24000
        encoded=packet(payload)
        def send():
            for item in (encoded[:2],encoded[2:9],encoded[9:320],encoded[320:]):
                self.a.sendall(item)
                time.sleep(.005)
        t=threading.Thread(target=send)
        t.start()
        self.assertEqual(self.read(),({'op':'snapshot'},payload))
        t.join(1)
        self.assertFalse(t.is_alive())

    def test_invalid_length_before_body(self):
        self.a.sendall(HEADER.pack(1,32001))
        with self.assertRaises(ValueError): self.read()

    def test_fragment_eof(self):
        self.a.sendall(HEADER.pack(9,12))
        self.a.close()
        with self.assertRaises(EOFError): self.read()

    def test_aggregate_load_and_highest_core(self):
        meter=CpuLoad()
        first=['cpu 45 0 5 130 20 0 0 0 0 0','cpu0 20 0 0 70 10 0 0 0','cpu1 25 0 5 60 10 0 0 0']
        second=['cpu 170 0 5 190 35 0 0 0 12 0','cpu0 120 0 0 70 10 0 0 0','cpu1 50 0 5 120 25 0 0 0']
        self.assertIsNone(meter.update(first,1,0,3000))
        self.assertEqual(meter.update(second,2,.45,4000),dict(cpuBusyPct=62.5,cpuPeakCorePct=100.,
                           cpuSupervisorPct=45.,cpuSampleMs=4000,cpuWindowMs=1000))
        self.assertIsNone(meter.update(first,3,.5,5000))


class LiveTelemetry(unittest.TestCase):
    def test_live_view_preserves_dynamic_fields_and_racing_sweep(self):
        points = [[12.0, 1.1, 7], [42.2, 1.7, 8]]
        packet = dict(lidar=dict(points=points, count=2, id=5),
                      navigation=dict(ticket=3), drive=dict(armed=True),
                      camera=dict(id=7), clock_ms=1700000000000)
        prepared = (points, json.dumps(points).encode())
        meta, body = _telemetry_reply(packet, prepared)
        self.assertEqual(meta['status'], 200)
        self.assertEqual(json.loads(body), packet)
        self.assertIn(prepared[1], body)
        packet['drive']['armed'] = False
        packet['camera']['id'] += 1
        packet['clock_ms'] += 100
        self.assertEqual(json.loads(_telemetry_reply(packet, prepared)[1]), packet)
        other = ([[1, 2, 3]], b'[[1,2,3]]')
        self.assertEqual(json.loads(_telemetry_reply(packet, other)[1]), packet)
        self.assertEqual(json.loads(_telemetry_reply(packet, None)[1]), packet)
        packet['lidar'] = {'id': 0, 'points': []}
        self.assertEqual(json.loads(_telemetry_reply(packet, prepared)[1]), packet)


class DecisionInputs(unittest.TestCase):
    def setUp(self):
        d,_=load_modules()
        self.d=d
        with ExitStack() as patches:
            for k,v in dict(samples={},map_reset=dict(ticket=2,pending=False,error=None),prepared_points=None,
                            home_history=deque(),pose_history=deque(),sequence=0,sensor_revision=0).items():
                patches.enter_context(patch.object(d,k,v))
            self.addCleanup(patches.pop_all().close)
        self.now=time.time()
        d.record('map',object())
        d.record('map_pose',dict(pose=[0.,.1,1.2],wheels_online=True,odom_stamp_ms=int(self.now*1000)))
        d.record('ros',dict(online=True,topics=['test']))
        d.record('drive_status',dict(armed=True,estop=False,rpm=[1,2]))
        d.record('ultrasonic_2',dict(state='live',meters=.32))
        self.pts=[[1.2,1.123,5],[1.4,2.,2]]
        self.sid=d.record('lidar',dict(points=self.pts,stamp=self.now,period=.1))

    def read(self,hint=None):
        meta,body=snapshot_reply(self.d,hint)
        self.assertEqual(meta['status'],200)
        return json.loads(body)

    def test_decision_uses_one_sensor_capture_including_load(self):
        d = self.d
        d.record('route_load', {'cpuBusyPct': 42})
        class Instrumented:
            def __init__(self):
                self.entries = 0
            def __enter__(self):
                self.entries += 1
            def __exit__(self, *_):
                return False
        probe = Instrumented()
        with patch.object(d, 'lock', probe):
            packet = self.read()
        self.assertEqual(probe.entries, 1)
        self.assertEqual(packet['load'], {'cpuBusyPct': 42})
        self.assertTrue(packet['drive']['armed'])

    def test_compare_actual_measurements(self):
        full=self.d.telemetry()
        compact=self.read()
        for k in ('lidar','ultrasonic','ultrasonic_stop','drive','mapping'):
            self.assertEqual(full[k],compact[k])
        self.assertEqual(full['ros']['online'],compact['ros']['online'])
        self.assertNotIn('camera',compact)
        self.assertEqual(compact['lidar']['points'],self.pts)

    def test_scan_does_not_cache_stop_ownership_or_reset(self):
        key=[2,self.sid,self.now,len(self.pts)]
        self.d.record('drive_status',dict(armed=False,estop=True,rpm=[0,0]))
        self.d.record('ultrasonic_stop','blocked')
        fresh=self.read(key)
        self.assertTrue(fresh['lidar']['reuse_points'])
        self.assertNotIn('points',fresh['lidar'])
        self.assertEqual(fresh['ultrasonic_stop'],'blocked')
        self.assertFalse(fresh['drive']['armed'])
        self.assertTrue(fresh['drive']['estop'])
        self.d.map_reset.update(ticket=3,pending=True)
        reset=self.read(key)
        self.assertEqual(reset['lidar']['points'],self.pts)
        self.assertEqual(reset['mapping']['id'],0)
        self.assertIsNone(reset['mapping']['pose'])

    def test_new_sweep_while_encoding_keeps_original(self):
        first=self.d.telemetry(decision=True)
        self.d.record('lidar',dict(points=[[90,1,3]],stamp=self.now+.1,period=.1))
        with patch.object(self.d,'telemetry',return_value=first):
            self.assertEqual(self.read()['lidar']['points'],self.pts)
        self.assertEqual(self.read()['lidar']['points'],[[90,1,3]])

    def test_freshness_checked_at_read(self):
        for k in ('drive_status','lidar','ultrasonic_2'):
            id_,stamp,data=self.d.samples[k]
            self.d.samples[k]=(id_,stamp-10,data)
        result=self.read()
        self.assertIsNone(result['drive'])
        self.assertEqual(result['lidar']['points'],[])
        self.assertEqual(result['ultrasonic']['2']['state'],'unavailable')
