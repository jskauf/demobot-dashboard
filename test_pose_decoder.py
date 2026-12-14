"""Synthetic tests without a detector, VDevice, or physical camera."""
import json
import unittest
import numpy as np
from pose_decoder import pose_people


class PoseDecoderTests(unittest.TestCase):
    def setUp(self):
        self.tensors = {(n, c): np.zeros((1, n, n, c), np.float32)
                        for c in (51, 64, 1) for n in (40, 20, 80)}
        self.outputs = {str(key): t for key, t in self.tensors.items()}

    def person(self, n=40, row=19, col=20, score=.8, distance=(4, 8, 5, 9)):
        self.tensors[n, 1][0, row, col, 0] = score
        box = self.tensors[n, 64][0, row, col].reshape(4, 16)
        box[:] = -100
        box[np.arange(4), distance] = 100
        joints = self.tensors[n, 51][0, row, col].reshape(17, 3)
        joints[:, :] = [.25, .25, 0]
        return joints

    def test_coordinates_and_scores(self):
        joints = self.person()
        joints[15] = [-1, 4.25, np.log(3)]
        joints[16] = [1, 8, 6]
        rows = pose_people(self.outputs, 640, 360, 0, 140)
        self.assertEqual(len(rows), 1)
        row, = rows
        self.assertEqual(row[:5], [.4125, .1222, .6375, .8778, .8])
        self.assertEqual(len(row[5]), 17)
        self.assertEqual(row[5][0], [.5125, .4778, .5])
        self.assertEqual(row[5][15], [.45, .8333, .75])
        self.assertEqual(row[5][16], [.55, 1., 0.])
        json.dumps(rows, allow_nan=False)

    def test_skips_duplicates_across_scales(self):
        self.person(40, 20, 20, .75, (4, 6, 4, 6))
        self.person(20, 10, 10, .92, (2, 3, 2, 3))
        self.person(80, 40, 40, .81, (8, 12, 8, 12))
        self.person(80, 40, 62, .73, (3, 5, 3, 5))
        rows = pose_people(self.outputs, 640, 640, 0, 0)
        self.assertEqual([r[4] for r in rows], [.92, .73])

    def test_rejects_padding_nonfinite_and_missing_output(self):
        self.person(80, 2, 20, .9, (1, 1, 1, 1))
        self.person(40, 20, 20, .49)
        self.person(20, 10, 10, np.nan)
        self.assertEqual(pose_people(self.outputs, 640, 360, 0, 140), [])
        self.person(40, 20, 25, .85)[10] = [np.nan, 0, 1]
        self.assertEqual(pose_people(self.outputs, 640, 360, 0, 140)[0][5][10][2], 0)
        self.outputs.popitem()
        with self.assertRaises(ValueError):
            pose_people(self.outputs, 640, 360, 0, 140)

    def test_bounds_payload_and_unbatched_heads(self):
        for i in range(20):
            self.person(80, 30, 3 * i + 5, .76, (1, 3, 1, 3))
        output = {k: v[0] for k, v in self.outputs.items()}
        rows = pose_people(output, 640, 360, 0, 140)
        self.assertEqual(len(rows), 12)
        encoded = json.dumps(rows, separators=(',', ':'), allow_nan=False)
        self.assertLess(len(encoded), 6000)


if __name__ == '__main__':
    unittest.main()
