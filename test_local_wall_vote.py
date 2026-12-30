"""Deterministic two-pose wall tests with no ROS or robot dependency."""
from dataclasses import replace
import json
import math
from pathlib import Path
import unittest

import numpy as np
from scipy.ndimage import distance_transform_edt

from drift_review import Frame
from local_wall_vote import vote, prepare_preview
from map_matching import scan_points

GEOMETRY = json.loads(Path(__file__).with_name('geometry.json').read_text())


def field(frame, pose, *, every=1, known=True):
    # Paint only measured endpoints, keeping the true and competing frames
    # distinct even when the scan is symmetric.
    free = np.ones((550,550), dtype=bool)
    pts = scan_points(frame.scan, GEOMETRY, degrees_per_bin=.5)[::every]
    x,y = np.floor((pts + pose[:2] + 2.75)/.01).astype(int).T
    free[y,x] = False
    distance = distance_transform_edt(free).astype(np.float32) * .01
    if not known:
        free.fill(False)
    return dict(free=free, distance=distance, origin=[-2.75,-2.75,0], res=.01)


class WallVote(unittest.TestCase):
    def test_sparse_distances_match_dense_for_edges_and_rotation(self):
        from test_adaptive_floor import tile
        from map_matching import prepare_map
        from map_alignment import wall_distances
        m=tile()
        m['origin']=[-.1,-.25,.45]
        dense, sparse=prepare_map(m),prepare_preview(m)
        rng=np.random.default_rng(735)
        points=rng.uniform(-3,3,size=(2000,2))
        for p in ([.5,1,.12],[0,0,.8],[100.,0,0]):
            np.testing.assert_allclose(wall_distances(dense,points,p),
                                       wall_distances(sparse,points,p),atol=1e-6)

    @classmethod
    def setUpClass(cls):
        sweep = [[a, 1.27 + .33*math.sin(a*.75), 20] for a in range(0,360,2)]
        cls.before = [-.18,.07,0.]
        cls.frame = Frame(dict(stamp=1.,id=1,points=sweep),GEOMETRY,[0.,0.,0.],[0.,0.,0.])
        cls.new = field(cls.frame,cls.frame.pose)
        cls.old = field(cls.frame,cls.before)
        cls.blank = dict(cls.new,free=np.zeros_like(cls.new['free']),
                         distance=np.full_like(cls.new['distance'],2.))
        cls.weak = field(cls.frame,cls.frame.pose,every=3)

    def check(self, reference=None, extension=None, preview=None, frame=None, before=None):
        result = vote(reference,extension,preview,frame or self.frame,before or self.before)
        json.dumps(result,allow_nan=False)
        return result

    def test_reference_wins_only_in_supported_direction(self):
        v=self.check(self.new)
        self.assertTrue(v['ok'])
        self.assertEqual(v['source'],'reference')
        self.assertGreater(v['support'],v['previousSupport'])
        self.assertLess(v['median'],v['previousMedian'])
        self.assertFalse(self.check(self.new,frame=replace(self.frame,pose=self.before),
                                    before=self.frame.pose)['ok'])

    def test_entirely_unknown_reference_permits_independent_saved_coverage(self):
        result=self.check(self.blank,self.new)
        self.assertTrue(result['ok'])
        self.assertEqual(result['source'],'saved-extension')
        result=self.check(self.blank,self.weak,self.new)
        self.assertEqual(self.check(self.weak)['state'],'uncertain')
        self.assertTrue(result['ok'])
        self.assertEqual(result['source'],'saved-preview')

    def test_no_cherry_picking_after_contradiction(self):
        for maps in [(self.old,self.new,self.new),(self.blank,self.old,self.new),
                     (self.weak,self.new,self.new)]:
            self.assertFalse(self.check(*maps)['ok'])

    def test_similar_matches_and_changing_mask_do_not_qualify(self):
        self.assertFalse(self.check(self.new,before=self.frame.pose)['ok'])
        both = dict(self.new,distance=np.minimum(self.old['distance'],self.new['distance']))
        self.assertFalse(self.check(both,self.new,self.new)['ok'])
        # Winning solely by landing in known area supplies no paired proof.
        concentrated=field(self.frame,self.frame.pose,known=False)
        self.assertFalse(self.check(concentrated,before=[1.,0.,0.])['ok'])

    def test_blind_bad_and_sparse_observations(self):
        self.assertFalse(self.check()['ok'])
        self.assertFalse(self.check(self.new,before=[math.nan,0,0])['ok'])
        self.assertFalse(self.check(self.new,frame=replace(self.frame,pose=None))['ok'])
        self.assertFalse(self.check(self.new,frame=replace(self.frame,scan={'points':[]}))['ok'])
        narrow=replace(self.frame,scan={'points':[[i/2,1+.25*math.sin(i),40] for i in range(70)]})
        self.assertFalse(self.check(field(narrow,narrow.pose),frame=narrow)['ok'])

    def test_evidence_cannot_hide_old_walls_behind_unknown(self):
        old_only=field(self.frame,self.before,known=False)
        self.assertFalse(self.check(old_only,self.new,self.new)['ok'])


if __name__=='__main__':
    unittest.main()
