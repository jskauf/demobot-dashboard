"""Synthetic Follow body bearings. No accelerator, camera or motor required."""
import json
import threading
import time
import unittest
from unittest.mock import Mock, patch

from follow_service import BearingFeed
from person_detector import _torso_center, _TorsoProbe
from test_detector_reid import detector_reply, feature, _descriptor


BOX = [.30, .0, .70, .90, .93]


def skeleton(hips=True, shoulders=False):
    joints = [[0.,0.,0.] for _ in range(17)]
    if hips:
        joints[11:13] = [[.37,.62,.91],[.55,.61,.92]]
    if shoulders:
        joints[5:7] = [[.38,.30,.89],[.58,.33,.91]]
    return [*BOX, joints]


class Torso(unittest.TestCase):
    def test_hips_or_shoulders_can_anchor_a_clipped_box(self):
        self.assertEqual(_torso_center(BOX,[skeleton()]),.46)
        self.assertEqual(_torso_center(BOX,[skeleton(False,True)]),.48)
        self.assertEqual(_torso_center(BOX,[skeleton(True,True)]),.47)

    def test_no_hint_from_ambiguous_weak_or_unrelated_points(self):
        for people in ([],[skeleton(),skeleton()],[skeleton(False,False)],
                       [[0,0,.4,.9,.95,skeleton()[-1]]]):
            self.assertIsNone(_torso_center(BOX,people))
        for joint in ([.55,.6,.2],[.99,.60,.99],[.44,.2,.99],[.55,.61,float('nan')]):
            row = skeleton()
            row[-1][12] = joint
            self.assertIsNone(_torso_center(BOX,[row]))
        row = skeleton(True,True)
        row[-1][5:7] = [[.58,.31,.9],[.68,.3,.9]]
        self.assertIsNone(_torso_center(BOX,[row]))

    @patch('person_detector.time.monotonic')
    def test_budget_and_fallback_keep_detection_first(self, clock):
        infer = Mock()
        probe = _TorsoProbe(infer, Mock(return_value=[skeleton()]))
        def read(boxes=None, private=True):
            return probe.read(10.,boxes if boxes is not None else [BOX],
                              ['vector' if private else None],b'frame',640,360,0,140)
        clock.return_value = 10.01
        for boxes in ([],[BOX,BOX],[[.3,.1,.7,.9,.9]]):
            self.assertIsNone(read(boxes))
        self.assertIsNone(read(private=False))
        clock.return_value = 10.05
        self.assertIsNone(read())
        infer.assert_not_called()
        clock.side_effect = [10.01,10.03,10.01,10.09,10.02]
        self.assertEqual(read(),.46)
        self.assertIsNone(read())  # late pose discarded
        self.assertIsNone(read())  # backoff
        self.assertEqual(infer.call_count,2)

    @patch('person_detector.time.monotonic',return_value=10.01)
    def test_pose_failure_backs_off_without_throwing(self, clock):
        infer = Mock(side_effect=RuntimeError('model unavailable'))
        probe = _TorsoProbe(infer,Mock())
        with patch('person_detector.sys.stderr'):
            for _ in range(2):
                self.assertIsNone(probe.read(10.,[BOX],['vector'],b'frame',640,360,0,140))
        self.assertEqual(infer.call_count,1)

    def test_only_current_private_output_carries_the_hint(self):
        vector = _descriptor(feature(5))
        stamp = int(time.time()*1000)
        p = detector_reply([BOX,dict(poseMs=9,legs=[None],reid=[vector],torsoX=.46)])
        cam = BearingFeed(lambda:(1,b'frame',stamp),p)
        done = threading.Event()
        cam.enable(True)
        worker = threading.Thread(target=cam.run,args=(done,),daemon=True)
        worker.start()
        try:
            with cam.condition:
                self.assertTrue(cam.condition.wait_for(lambda:cam.last is not None,timeout=.8))
            sample, _ = cam.read()
            self.assertEqual(sample['torsoX'],.46)
            self.assertEqual(sample['boxes'],[BOX])
            self.assertEqual(sample['reid'],[vector])
            self.assertEqual(json.loads(cam.for_video(1)),[BOX,dict(poseMs=stamp,legs=[None])])
            self.assertNotIn('torsoX',repr(p.results))
            cam.enable(False)
            self.assertIsNone(cam.read()[0])
        finally:
            done.set()
            worker.join(1)
            p.close()

    def test_no_appearance_proof_or_invalid_float_suppresses_hint(self):
        for desc,x in [(None,.46),(_descriptor(feature(1)),1.2),(_descriptor(feature(2)),True)]:
            p = detector_reply([BOX,dict(poseMs=9,legs=[None],reid=[desc],torsoX=x)])
            hints = []
            try:
                data = p.boxes(b'frame',bearing_only=True,descriptors=[],torso=hints)
                self.assertEqual(hints,[])
                self.assertEqual(json.loads(data)[0],BOX)
            finally:
                p.close()
