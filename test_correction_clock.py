import math
from types import SimpleNamespace
import unittest
from correction_clock import CorrectionClock, FrameReview, WallVotes, transport


class Timing(unittest.TestCase):
    def test_tf_republish_never_refreshes_scan(self):
        c=CorrectionClock()
        tf=[-.0522,9.1907,1.2857]
        od=[-13.77,2.27,1.48]
        p=transport(tf,[0,0,0],od)
        self.assertFalse(c.sample(tf,10020))
        c.observe(1000,10200,p,od)
        self.assertEqual(c.sample(tf,10250),dict(slam_scan_ms=1000,slam_result_ms=10200,
            slam_latency_ms=9200,slam_age_ms=9250,slam_tf_seen_ms=10020))
        c.observe(10200,10320,[0,1,0],[0,0,0])
        self.assertEqual(c.sample(tf,10400)['slam_age_ms'],9400)
        self.assertFalse(c.sample([1,1,1],10400))
        c.reset(10500)
        c.observe(5000,10600,p,od)
        self.assertFalse(c.sample(tf,10600))

    def test_multiple_distinct_fresh_wall_matches_same_frame(self):
        votes=WallVotes()
        def add(k,i,t,x=0,source='reference',ok=True):
            f=SimpleNamespace(scan={'id':i},stamp=t,pose=[x,0,0],odom=[0,0,0])
            return votes.add(k,f,dict(ok=ok,source=source))
        self.assertIsNone(add(1,1,10))
        self.assertIsNone(add(1,1,10.1))
        self.assertIsNone(add(2,2,10.2))
        self.assertIsNone(add(2,3,10.3,source='saved-preview'))
        self.assertIsNone(add(2,4,10.4))
        self.assertIsNone(add(2,5,10.5,x=.04))
        self.assertIsNone(add(2,6,11))
        self.assertIsNone(add(2,7,11.1,ok=False))
        self.assertIsNone(add(2,8,11.2))
        self.assertEqual(add(2,9,11.3)['scan'],9)

    def test_staged_steering_with_fresh_proof_leaves_raw_pose_unchanged(self):
        track=FrameReview()
        key=('ros','floor',3)
        def step(t,shift,proof=None,drift=False,session=key):
            x=(t-10000)*.0001
            info=dict(pose=[x+shift,0,0],odom_pose=[x,0,0],wheels_online=True,
                      pose_stamp_ms=t,odom_stamp_ms=t)
            track.update(session,info,dict(frameProof=proof,frameVote={'ok':True},drift=drift),t)
            self.assertEqual(info['pose'][0],x+shift)
            return info.get('frame_review')
        for t in range(10000,10150,25):
            self.assertIsNone(step(t,0))
        h=step(10150,-.06)
        self.assertFalse(h['ok'])
        j=step(10175,-.115)
        self.assertNotEqual(j['id'],h['id'])
        vote=dict(id=j['id'],key=key,stamp=10.32,pose=[-.083,0,0],odom=[.032,0,0])
        self.assertFalse(step(10325,-.115,dict(vote,id=h['id']))['ok'])
        self.assertFalse(step(10350,-.115,dict(vote,key=('old','floor',3)))['ok'])
        self.assertFalse(step(10375,-.115,dict(vote,pose=[0,0,0]))['ok'])
        s=step(10400,-.115,vote)
        self.assertTrue(s['ok'])
        self.assertAlmostEqual(s['steering'][0],.04)
        self.assertAlmostEqual(step(10525,-.115,vote)['steering'][0],.0525-.115/2)
        self.assertTrue(step(10650,-.115,vote)['settled'])
        self.assertFalse(step(10675,-.115,vote)['ok'])
        self.assertFalse(step(10700,-.115,dict(vote,stamp=10.6),True)['ok'])
        self.assertIsNone(step(10725,-.115,vote,session=('ros','floor',4)))
