import unittest, json, time, threading, struct
from unittest.mock import Mock,patch
from follow_service import BearingFeed
from person_detector import People
class TestBearing(unittest.TestCase):
    def test_worker_no_progress_closes_and_recovers(self):
        p=People()
        p.ready=True
        p.process=Mock()
        p.link=Mock()
        p.link.recv.side_effect=[struct.pack('!H',4),b'null']*2
        with patch('person_detector.time.monotonic', return_value=100):
            self.assertEqual(p.boxes(b'x'),b'null')
            self.assertIsNotNone(p.process)
        with patch('person_detector.time.monotonic', return_value=101):
            self.assertEqual(p.boxes(b'x'),b'null')
            self.assertIsNone(p.process)
            self.assertGreater(p.retry_at,101)

    def test_no_detection_loop_when_idle_and_single_inference_on_follow(self):
        seen=[]
        shutdown=threading.Event()
        def detect(*args,**kwargs):
            seen.append(kwargs)
            return json.dumps([{'poseMs':101,'legs':[]}]).encode()
        cam=BearingFeed(lambda:(1,b'raw',101),Mock(boxes=detect))
        th=threading.Thread(target=cam.run,args=(shutdown,),daemon=True)
        th.start()
        try:
            self.assertIsNone(cam.for_video(1))
            self.assertFalse(seen)
            cam.enable(True)
            with cam.condition:
                self.assertTrue(cam.condition.wait_for(lambda:cam.last is not None,timeout=.8))
            self.assertEqual(len(seen),1)
            self.assertTrue(seen[0]['bearing_only'])
            self.assertEqual(cam.read()[1],'empty')
            self.assertEqual(json.loads(cam.for_video(1))[-1]['poseMs'],101)
            cam.enable(False)
            self.assertIsNone(cam.read()[0])
        finally:
            shutdown.set()
            th.join(1)
