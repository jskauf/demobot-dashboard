import unittest, json, struct, time, threading
from unittest.mock import Mock
from concurrent.futures import ThreadPoolExecutor
from person_detector import People, BEARING_ONLY

class Shared(unittest.TestCase):
    def setUp(self):
        p=self.p=People()
        p.ready=True
        p.link=p.process=Mock()
        self.calls=[]
        self.stamp=int(time.time()*1000)
        def send(payload):
            self.calls.append(struct.unpack('!I',payload[:4])[0])
            time.sleep(.032)
            data=json.dumps([[.3,0,.7,.8,.9],{'poseMs':self.stamp+100,'legs':[None]}]).encode()
            p.link.recv.side_effect=[struct.pack('!H',len(data)),data]
        p.link.sendall.side_effect=send
    def test_simultaneous_same_frame_one_result(self):
        def ask(i):
            return self.p.boxes(b'image',frame_id=123,captured_ms=self.stamp,bearing_only=True)
        with ThreadPoolExecutor(max_workers=3) as pool:
            answers=list(pool.map(ask,range(3)))
        self.assertEqual(len(set(answers)),1)
        self.assertEqual(self.calls,[5|BEARING_ONLY])
        self.assertEqual(json.loads(answers[0])[-1]['poseMs'],self.stamp)
    def test_expired_not_reused(self):
        p=self.p
        self.assertNotEqual(p.boxes(b'image',frame_id=123,captured_ms=self.stamp),b'null')
        self.assertEqual(p.boxes(b'image',frame_id=123,captured_ms=self.stamp-400),b'null')
        self.assertNotEqual(p.boxes(b'other',frame_id=124,captured_ms=self.stamp),b'null')
        self.assertEqual(self.calls,[5,5])
