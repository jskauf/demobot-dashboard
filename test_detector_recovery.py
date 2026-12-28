"""Offline detector protocol checks. No camera, model or motor service required."""
import base64
import contextlib
import io
import json
import socket
import struct
import threading
import time
import unittest
from unittest.mock import Mock, patch

import person_detector as pd


def stamp():
    return time.time_ns()//1_000_000


def read_request(stream):
    flags, = struct.unpack('!I',stream.read(4))
    tag = stream.read(pd._TAG.size)
    jpeg = stream.read(flags & ~(pd.WITH_REID | pd.BEARING_ONLY))
    return tag, jpeg


def reply(tag, rows):
    body = json.dumps(rows).encode()
    return struct.pack('!H',len(body))+tag+pd._MEASURE.pack(1600,pd._PROGRESS)+body


def wait_for(check, timeout=1.):
    end = time.monotonic()+timeout
    while not check():
        if time.monotonic() >= end:
            raise AssertionError('Timed out waiting for detector transition')
        time.sleep(.001)


class DetectorRecovery(unittest.TestCase):
    def attach(self, serve):
        """Use the production startup handshake and both halves of the socket."""
        p = pd.People()
        p.process = proc = Mock()
        p.ready, p.started, p.generation = False, time.monotonic(), 31
        p.link, peer = socket.socketpair()
        errors = []
        def run():
            try:
                with peer,peer.makefile('rb') as stream:
                    serve(peer,stream)
            except Exception as exc:
                errors.append(exc)
        worker = threading.Thread(target=run,daemon=True)
        worker.start()
        def cleanup():
            p.close()
            worker.join(2)
            self.assertFalse(worker.is_alive())
            if errors:
                raise errors[0]
        self.addCleanup(cleanup)
        self.assertTrue(pd.select.select([p.link],[],[],1)[0])
        return p,proc

    def test_tagged_worker_delivers_private_vectors_only_to_follow(self):
        token = base64.b64encode(bytes([7])*512).decode()
        def model(jpeg,partial,bearing,private):
            self.assertEqual((jpeg,bearing,private),(b'example-image',True,True))
            return [[.1,.1,.9,.9,.9],{'poseMs':3,'reid':[token]}]
        p,_ = self.attach(lambda conn,f: pd._serve(conn,f,model,tagged=True))
        t = stamp()
        vectors = []
        p.log_at = 0
        with contextlib.redirect_stderr(io.StringIO()) as log:
            data = p.boxes(b'example-image',frame_id=10,captured_ms=t,bearing_only=True,descriptors=vectors)
            wait_for(lambda: 'Detector timing' in log.getvalue())
        self.assertEqual(vectors,[token])
        self.assertEqual(json.loads(data)[-1],{'poseMs':t})
        self.assertEqual(p.boxes(b'example-image',frame_id=10,captured_ms=t),data)
        self.assertEqual(p.sequence,1)
        self.assertIn('inferenceWaitMaxMs',log.getvalue())
        for item in [token,'example-image','reid']:
            self.assertNotIn(item,log.getvalue()+repr(p.results))

    def test_late_split_reply_drained_and_never_used_for_new_frame(self):
        for split in (1,-2):
            with self.subTest(split=split):
                resume = threading.Event()
                token = base64.b64encode(bytes([3])*512).decode()
                def serve(conn,stream):
                    conn.sendall(b'T')
                    tag,_ = read_request(stream)
                    self.assertEqual(pd._TAG.unpack(tag),(31,12,1))
                    old = reply(tag,[[.1,.2,.8,.9,.6],{'reid':[token]}])
                    conn.sendall(old[:split])
                    self.assertTrue(resume.wait(1))
                    conn.sendall(old[split:])
                    tag,_ = read_request(stream)
                    self.assertEqual(pd._TAG.unpack(tag),(31,13,2))
                    conn.sendall(reply(tag,[{'poseMs':0}]))
                p,proc = self.attach(serve)
                vectors = []
                self.assertEqual(p.boxes(b'old',frame_id=12,captured_ms=stamp(),
                                         bearing_only=True,descriptors=vectors),b'null')
                self.assertEqual(vectors,[])
                self.assertIs(p.process,proc)
                resume.set()
                t = stamp()
                latest = p.boxes(b'new',frame_id=13,captured_ms=t,bearing_only=True,descriptors=vectors)
                self.assertEqual(json.loads(latest),[{'poseMs':t}])
                self.assertEqual(vectors,[])
                self.assertEqual(list(p.results),[(13,t)])
                self.assertEqual(p.stats['lateReplies'],1)
                self.assertEqual(p.stats['frameTimeouts'],1)
                self.assertIs(p.process,proc)

    @patch.object(pd,'FRAME_TIMEOUT',.5)
    def test_replaces_waiting_frame_without_pipelining(self):
        ready, release = threading.Event(), threading.Event()
        seen = []
        def serve(conn,stream):
            conn.sendall(b'T')
            tag,data = read_request(stream)
            seen.append(data)
            ready.set()
            self.assertTrue(release.wait(1))
            self.assertFalse(pd.select.select([conn],[],[],0)[0])
            conn.sendall(reply(tag,[{'poseMs':0}]))
            tag,data = read_request(stream)
            seen.append(data)
            conn.sendall(reply(tag,[{'poseMs':0}]))
        p,_ = self.attach(serve)
        with pd.ThreadPoolExecutor(max_workers=3) as pool:
            first = pool.submit(p.boxes,b'first',frame_id=1)
            self.assertTrue(ready.wait(1))
            old = pool.submit(p.boxes,b'older',frame_id=2)
            wait_for(lambda: p.latest is not None)
            fresh = pool.submit(p.boxes,b'fresh',frame_id=3)
            self.assertEqual(old.result(1),b'null')
            release.set()
            self.assertNotEqual(first.result(1),b'null')
            self.assertNotEqual(fresh.result(1),b'null')
        self.assertEqual(seen,[b'first',b'fresh'])
        self.assertEqual(p.stats['replaced'],1)

    def test_rejects_wrong_generation_frame_or_request_and_dead_stream(self):
        for field in (0,1,2,None):
            with self.subTest(field=field):
                def serve(conn,stream):
                    conn.sendall(b'T')
                    tag,_ = read_request(stream)
                    if field is not None:
                        bad = list(pd._TAG.unpack(tag))
                        bad[field] += 1
                        conn.sendall(reply(pd._TAG.pack(*bad),[{'poseMs':0}]))
                p,_ = self.attach(serve)
                self.assertEqual(p.boxes(b'x',frame_id=8,captured_ms=stamp()),b'null')
                self.assertIsNone(p.process)
                self.assertFalse(p.results)
                self.assertEqual(p.stats['restarts'],1)
                self.assertGreater(p.retry_at,time.monotonic())

    @patch.object(pd,'WORKER_TIMEOUT',.19)
    def test_hung_socket_expires_even_without_another_request(self):
        def serve(conn,stream):
            conn.sendall(b'T')
            read_request(stream)
            conn.sendall(b'\0')  # incomplete header
            self.assertEqual(stream.read(1),b'')
        p,_ = self.attach(serve)
        self.assertEqual(p.boxes(b'x',frame_id=1,captured_ms=stamp()),b'null')
        self.assertIsNotNone(p.process)
        wait_for(lambda: p.process is None)
        self.assertEqual(p.stats['restarts'],1)
        self.assertEqual(p.stage,'header')
        self.assertFalse(p.results)

    def test_stale_on_arrival_is_discarded(self):
        def serve(conn,stream):
            conn.sendall(b'T')
            tag,_ = read_request(stream)
            clock.return_value = 10.3
            conn.sendall(reply(tag,[{'poseMs':0}]))
        p,proc = self.attach(serve)
        with patch.object(pd.time,'time',return_value=10.) as clock:
            self.assertEqual(p.boxes(b'x',frame_id=1,captured_ms=10000),b'null')
        self.assertFalse(p.results)
        self.assertIs(p.process,proc)

    def test_new_generation_recovers_after_broken_stream(self):
        def failed(conn,stream):
            conn.sendall(b'T')
            read_request(stream)
        p,_ = self.attach(failed)
        self.assertEqual(p.boxes(b'old',frame_id=1),b'null')
        self.assertIsNone(p.process)
        p.retry_at = 0  # simulate expiry of restart backoff
        def restart():
            p.generation += 1
            p.process = Mock()
            p.link = Mock()
            p.ready = p.tagged = True
            def send(data):
                header = data[4:4+pd._TAG.size]
                self.assertEqual(pd._TAG.unpack(header),(32,2,2))
                packet = reply(header,[{'poseMs':0}])
                offset = 2+pd._TAG.size+pd._MEASURE.size
                p.link.recv.side_effect = [packet[:offset],packet[offset:]]
            p.link.sendall.side_effect = send
        with patch.object(p,'_open',side_effect=restart):
            t = stamp()
            self.assertEqual(json.loads(p.boxes(b'fresh',frame_id=2,captured_ms=t)),[{'poseMs':t}])
        self.assertEqual(p.failures,0)

    def test_completed_late_inference_is_progress_but_never_a_new_detection(self):
        def serve(conn,stream):
            conn.sendall(b'T')
            tag,_ = read_request(stream)
            conn.sendall(reply(tag,None))
        p,proc = self.attach(serve)
        p.null_since = time.monotonic()-2*pd.WORKER_TIMEOUT
        self.assertEqual(p.boxes(b'x',frame_id=7,captured_ms=stamp()),b'null')
        self.assertIs(p.process,proc)
        self.assertEqual(p.reason,'inference delayed')
        self.assertFalse(p.results)
