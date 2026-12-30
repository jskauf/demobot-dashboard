"""Control path tests using local memory and private socket pairs only."""
import json
import socket
import sys
import threading
import time
import unittest
import zlib
from pathlib import Path
from unittest.mock import patch

import compute_pool
import control_bus
import decision_slot
import motor_link
import test_control_latency


class Channels(unittest.TestCase):
    def pair(self):
        a,b=socket.socketpair()
        self.addCleanup(a.close)
        self.addCleanup(b.close)
        a.setblocking(False)
        b.settimeout(1)
        return a,b

    def test_expired_request_never_written(self):
        a,b=self.pair()
        with self.assertRaises(TimeoutError):
            motor_link.exchange(a,b'no',time.monotonic_ns()-1)
        b.setblocking(False)
        with self.assertRaises(BlockingIOError):
            b.recv(1)

    def test_single_request_and_fragmented_motor_feedback(self):
        a,b=self.pair()
        link=motor_link.MotorLink('unused')
        link.connection=a
        seen=[]
        def motor():
            seen.append(b.recv(4096))
            b.sendall(b'{"code":200,')
            time.sleep(.007)
            b.sendall(b'"body":{"mine":true,"cmd_seq":4}}\n')
        worker=threading.Thread(target=motor)
        worker.start()
        code,reply=link.call('/cmd',dict(v=0,w=0))
        worker.join(1)
        self.assertEqual((code,reply['mine'],link.timing['cmdSeq']),(200,True,4))
        self.assertEqual(json.loads(seen[0])['path'],'/cmd')
        b.setblocking(False)
        with self.assertRaises(BlockingIOError):
            b.recv(1)

    def test_partial_write_never_resends_prefix(self):
        a,b=self.pair()
        a.setsockopt(socket.SOL_SOCKET,socket.SO_SNDBUF,4096)
        req=b'abcdef'*40000+b'\n'
        buf=bytearray()
        def slow():
            time.sleep(.01)
            while len(buf)<len(req):
                chunk=b.recv(8192)
                if not chunk:return
                buf.extend(chunk)
            b.sendall(b'ok\n')
        worker=threading.Thread(target=slow)
        worker.start()
        self.assertEqual(motor_link.exchange(a,req,time.monotonic_ns()+10**9),b'ok\n')
        worker.join(1)
        self.assertEqual(buf,req)

    def test_incomplete_feedback_expires(self):
        a,b=self.pair()
        b.sendall(b'partial')
        with self.assertRaises(TimeoutError):
            motor_link.exchange(a,b'one\n',time.monotonic_ns()+30_000_000)
        self.assertEqual(b.recv(99),b'one\n')

    def test_control_reuses_timeout_and_fails_on_partial_frame(self):
        a,b=self.pair()
        rd=control_bus.FramedReader()
        rd.control=True
        b.settimeout(control_bus.REPLY_TIMEOUT)
        control_bus.send_packet(a,{'op':'command'})
        self.assertEqual(rd.read(b,time.monotonic()+10,20),({'op':'command'},b''))
        self.assertEqual(b.gettimeout(),control_bus.REPLY_TIMEOUT)
        a.sendall(b'x')
        with self.assertRaises(socket.timeout):
            rd.read(b,time.monotonic()+.03,20)

    def test_isolate_auxiliary_threads_preserves_leader_and_small_masks(self):
        tasks=[Path('/proc/30/task')/str(x) for x in (30,32,33)]
        with patch.object(compute_pool.sys,'platform','linux'), \
             patch.object(Path,'iterdir',return_value=tasks),patch.object(Path,'is_dir',return_value=True), \
             patch.object(compute_pool.os,'sched_getaffinity',create=True,
                          side_effect=lambda tid:{1,3} if tid==33 else {1,2,3,4}), \
             patch.object(compute_pool.os,'sched_setaffinity',create=True) as setter:
            self.assertEqual(compute_pool.isolate_route_helpers(30),1)
            setter.assert_called_once_with(32,{1,2,3})


class Poses(unittest.TestCase):
    def setUp(self):
        fixture=test_control_latency.DecisionInputs()
        fixture.setUp()
        self.addCleanup(fixture.doCleanups)
        self.d=d=fixture.d
        # Local memory emulates the Linux shared descriptor on macOS.
        region=self.slot=decision_slot.DecisionSlot.__new__(decision_slot.DecisionSlot)
        with patch.object(decision_slot.os,'memfd_create',create=True,return_value=777), \
             patch.object(decision_slot.os,'MFD_CLOEXEC',create=True,new=0), \
             patch.object(decision_slot.os,'ftruncate'),patch.object(decision_slot.os,'open'), \
             patch.object(decision_slot.os,'close'),patch.object(decision_slot.mmap,'mmap',return_value=bytearray(2050000)):
            region.__init__()
        for key,value in [('decision_slot',region),('proc',object()),('cancelled',False),('state',{})]:
            p=patch.object(d.routes,key,value)
            p.start()
            self.addCleanup(p.stop)
        self.assertTrue(region.prepare(d))

    def snapshot(self):
        slot=self.slot
        seq,n,crc,start,end=decision_slot.HEADER.unpack_from(slot.buffer)
        self.assertTrue(seq)
        self.assertLessEqual(end-start,25000)
        raw=slot.buffer[28:28+n]
        self.assertEqual(crc,zlib.crc32(raw))
        return json.loads(raw)

    def test_inline_pose_updates_anchor_and_preserves_freshness(self):
        d,s=self.d,self.slot
        t=int(time.time()*1000)
        d.pose_history.clear()
        d.record('lidar',dict(stamp=t/1000,period=.1,slot_count=500,points=[[0,1,42]]))
        def update(stamp,x):
            d.record('map_pose',dict(odom_stamp_ms=stamp,pose=[x,0,0],wheels_online=True,
                     odom_pose=[x,0,0]),pose_writer=s)
            self.assertEqual(s.buffer[:4],bytes(4))
            s.publish_pose(d)
        update(t-20,0)
        self.assertNotIn('scan_odom',self.snapshot()['lidar'])
        update(t+20,.01)
        result=self.snapshot()
        self.assertAlmostEqual(result['lidar']['scan_odom'][0],.005)
        self.assertEqual(result['mapping']['pose'],[.01,0,0])
        self.assertTrue(s.reused_scans)
        d.record('map_pose',dict(pose=None,wheels_online=False),pose_writer=s)
        s.publish_pose(d)
        self.assertNotIn('scan_odom',self.snapshot()['lidar'])
        self.assertFalse(self.snapshot()['mapping']['wheels_online'])

    def test_pose_racing_renewal_stays_invalid(self):
        d,s=self.d,self.slot
        with s.writer:
            d.record('map_pose',dict(pose=None,wheels_online=False),pose_writer=s)
            s.publish_pose(d)
        self.assertTrue(s.wake.is_set())
        self.assertEqual(s.buffer[:4],bytes(4))
        self.assertTrue(s.prepare(d))
        self.assertFalse(self.snapshot()['mapping']['wheels_online'])

    def test_mapping_handler_refreshes_after_unlock_and_rejects_old_pose(self):
        d,s = self.d,self.slot
        handler = d.Handler.__new__(d.Handler)
        replies = []
        handler.send = lambda code,data:replies.append(code)
        t = int(time.time()*1000)
        data = dict(wheels_online=True, ticket=2, pose_emitted_ms=t,
                    pose_stamp_ms=t, odom_stamp_ms=t, odom_pose=[0,0,0])
        original = s.publish_pose
        def checked(mod):
            self.assertFalse(d.lock._is_owned())
            original(mod)
        # load_modules() removes the mocked dashboard import after loading.
        with patch.dict(sys.modules,{d.__name__:d}), patch.object(s,'publish_pose',checked), \
                patch.object(d.map_library,'bridge',return_value=None):
            handler.receive_mapping(data,[.1,0,0])
            handler.receive_mapping(dict(data,pose_emitted_ms=t-1),[.6,0,0])
        self.assertEqual(replies,[200,200])
        self.assertEqual(s.pose_writes,1)
        self.assertEqual(self.snapshot()['mapping']['pose'],[.1,0,0])

    def test_motion_cannot_mix_with_a_new_floor_or_clearance(self):
        d,s = self.d,self.slot
        original = s.encode
        def change(packet,prepared):
            body = original(packet,prepared)
            with d.lock:
                d.invalidate_decision('floor')
            return body
        with patch.object(s,'encode',change):
            s.publish_pose(d)
        self.assertEqual(s.buffer[:4],bytes(4))
        self.assertTrue(s.wake.is_set())
        self.assertEqual(s.superseded,1)

    def test_new_scan_and_reset_cannot_reuse_old_state(self):
        d,s=self.d,self.slot
        d.record('lidar',dict(points=[[0,2,3]],stamp=time.time(),period=.1))
        s.publish_pose(d)
        self.assertEqual(self.snapshot()['lidar']['points'],[[0,2,3]])
        with d.lock:
            d.invalidate_decision()
            d.map_reset.update(ticket=3,pending=True)
        s.publish_pose(d)
        self.assertEqual(s.buffer[:4],bytes(4))
