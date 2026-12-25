"""Synthetic, motor-free checks for the private YOLO + OSNet crop path."""
import base64
import json
import socket
import struct
import threading
import time
import unittest
from unittest.mock import Mock
import numpy as np
from PIL import Image
from follow_service import BearingFeed
from person_detector import (BEARING_ONLY, WITH_REID, People, _appearance, _descriptor, _probe_reid,
                             _serve, _valid_descriptor)

BOX = [.1, .05, .5, .95, .84]

def feature(i):
    out = np.zeros((1,512), np.float32)
    out[0,i] = 1.
    return out

def detector_reply(rows):
    detector = People()
    detector.ready = True
    detector.process = Mock()
    detector.link = Mock()
    def send(request):
        data = json.dumps(rows).encode()
        detector.link.recv.side_effect = [struct.pack('!H',len(data)),data]
    detector.link.sendall.side_effect = send
    return detector


class Crops(unittest.TestCase):
    def test_quantization_and_invalid_results(self):
        original = np.linspace(-1., .75, 512)
        encoded = _descriptor(original)
        decoded = np.frombuffer(base64.b64decode(encoded),np.int8)
        self.assertEqual(decoded.shape, (512,))
        self.assertEqual(decoded[0], -127)
        self.assertGreater(np.dot(decoded,original)/(np.linalg.norm(decoded)*np.linalg.norm(original)), .9999)
        self.assertEqual(_valid_descriptor(encoded),encoded)
        for item in (None, {}, encoded[:-4], '?'*len(encoded), base64.b64encode(bytes(512)).decode()):
            self.assertIsNone(_valid_descriptor(item))
        for output in (np.ones(511), np.zeros(512), np.ones((2,256)), np.full(512,np.nan), np.full(512,np.inf)):
            self.assertIsNone(_descriptor(output))
        with self.assertRaises(ValueError):
            _probe_reid(lambda batch:{'fc':np.zeros((1,512))})

    def test_rgb_alignment_and_bounded_inference(self):
        image = Image.new('RGB',(600,300))
        for i in range(6):
            image.paste((i,128,220), (i*100,0,(i+1)*100,300))
        boxes = [[i/6,0,(i+1)/6,1,score] for i,score in enumerate([.60,.92,.88,.95,.85,.69])]
        boxes.append([.8,0,.81,.04,.99]) # too small even if high confidence
        seen = []
        partial = [None]
        def network(batch):
            self.assertEqual(batch.shape,(1,256,128,3))
            self.assertEqual(batch.dtype,np.uint8)
            i,g,b = batch[0,0,0]
            self.assertEqual((g,b),(128,220))
            seen.append(partial[-1])
            return {'fc':feature(i)}
        result = _appearance(image, boxes, network, {'poseMs':5}, partial)
        self.assertEqual(len(seen),4)
        self.assertEqual(seen[1]['reid'], [None]*3+[_descriptor(feature(3))]+[None]*3)
        self.assertEqual(result, [None]+[_descriptor(feature(i)) for i in range(1,5)]+[None,None])
        self.assertEqual(partial[-1]['reid'], result)


class PrivateChannel(unittest.TestCase):
    def test_private_to_public_cache_and_unstamped_calls(self):
        vector = _descriptor(feature(5))
        p = detector_reply([BOX,dict(poseMs=9, legs=[None], reid=[vector])])
        now = int(time.time()*1000)
        private = []
        payload = p.boxes(b'x',frame_id=5,captured_ms=now,bearing_only=True,descriptors=private)
        self.assertEqual(private,[vector])
        self.assertEqual(p.link.sendall.call_args.args[0],struct.pack('!I',1 | WITH_REID | BEARING_ONLY)+b'x')
        self.assertEqual(json.loads(payload),[BOX,dict(poseMs=now,legs=[None])])
        self.assertEqual(p.boxes(b'x',frame_id=5,captured_ms=now),payload)
        self.assertEqual(p.link.sendall.call_count,1)
        self.assertNotIn(vector,repr(p.results))
        self.assertNotIn(b'reid',p.boxes(b'x',bearing_only=True))
        self.assertEqual(p.link.sendall.call_args.args[0],struct.pack('!I',1|BEARING_ONLY)+b'x')

    def test_bad_descriptor_does_not_drop_current_boxes(self):
        p = detector_reply([BOX,dict(poseMs=1,reid=['not a vector'])])
        private = []
        data = p.boxes(b'x',bearing_only=True,descriptors=private)
        self.assertEqual(private,[None])
        self.assertEqual(json.loads(data),[BOX,dict(poseMs=1)])

    def test_bearing_private_and_stop(self):
        vector = _descriptor(feature(11))
        p = detector_reply([BOX,dict(poseMs=3,legs=[None],reid=[vector])])
        stamp = int(time.time()*1000)
        cam = BearingFeed(lambda:(1,b'jpeg',stamp),p)
        stop = threading.Event()
        cam.enable(True)
        worker = threading.Thread(target=cam.run,args=(stop,),daemon=True)
        worker.start()
        try:
            with cam.condition:
                self.assertTrue(cam.condition.wait_for(lambda: cam.last is not None, .8))
            self.assertEqual(cam.read()[0]['reid'],[vector])
            self.assertEqual(json.loads(cam.for_video(1)),[BOX,dict(poseMs=stamp,legs=[None])])
            self.assertNotIn(vector,repr(cam.boxes))
            cam.enable(False)
            self.assertIsNone(cam.read()[0])
            self.assertFalse(cam.boxes)
        finally:
            stop.set()
            worker.join(1)

    def test_no_old_identity_after_immediate_restart(self):
        waiting,release,stop = threading.Event(),threading.Event(),threading.Event()
        def detect(*args,**kwargs):
            waiting.set()
            release.wait(.5)
            kwargs['descriptors'].append(_descriptor(feature(22)))
            stop.set()
            return json.dumps([BOX,{'poseMs':10}]).encode()
        cam = BearingFeed(lambda:(1,b'jpeg',10),Mock(boxes=detect))
        cam.enable(True)
        worker = threading.Thread(target=cam.run,args=(stop,),daemon=True)
        worker.start()
        try:
            self.assertTrue(waiting.wait(.5))
            cam.enable(False)
            cam.enable(True)
        finally:
            release.set()
            worker.join(1)
        self.assertIsNone(cam.read()[0])
        self.assertFalse(cam.boxes)

    def test_partial_timeout_does_not_backfill_future_frames(self):
        a,b = socket.socketpair()
        resume,done = threading.Event(),threading.Event()
        vector = _descriptor(feature(17))
        def infer(jpeg,partial,bearing,private):
            if jpeg==b'a' and bearing and private:
                partial.extend([BOX,BOX,{'reid':[vector,None]}])
                resume.wait(1)
                done.set()
                return [BOX,BOX,{'reid':[vector,vector]}]
            return [{'poseMs':2}]
        def work():
            with a,a.makefile('rb') as stream:
                _serve(a,stream,infer)
        worker = threading.Thread(target=work,daemon=True)
        worker.start()
        def ask(c):
            b.sendall(struct.pack('!I',1|BEARING_ONLY|WITH_REID)+c)
            n, = struct.unpack('!H',b.recv(2))
            return json.loads(b.recv(n))
        try:
            b.settimeout(1)
            self.assertEqual(b.recv(1),b'R')
            self.assertEqual(ask(b'a')[-1]['reid'],[vector,None])
            self.assertIsNone(ask(b'b'))
            resume.set()
            self.assertTrue(done.wait(.5))
            self.assertEqual(ask(b'c'),[{'poseMs':2}])
        finally:
            resume.set()
            b.close()
            worker.join(1)
