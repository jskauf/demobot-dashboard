"""Karto's two angular lattices must both admit zero in the deployed profile."""
import math
from pathlib import Path
import unittest


class HeadingLattice(unittest.TestCase):
    def test_heading_search_includes_no_change(self):
        rows = Path(__file__).with_name("slam.yaml").read_text().splitlines()
        fields = dict(line.split("#")[0].strip().split(": ", 1) for line in rows
                      if ": " in line.split("#")[0])
        coarse_span = float(fields["coarse_search_angle_offset"])
        coarse_step = float(fields["coarse_angle_resolution"])
        fine_step = float(fields["fine_search_angle_offset"])
        for span, step in [(coarse_span, coarse_step), (coarse_step / 2, fine_step)]:
            self.assertGreater(step, 0.)
            self.assertGreaterEqual(span, step)
            turns = [-span + step * i for i in range(round(2 * span / step) + 1)]
            self.assertEqual(len(turns) % 2, 1)
            self.assertAlmostEqual(turns[len(turns) // 2], 0.)
            for a,b in zip(turns, reversed(turns)):
                self.assertAlmostEqual(a, -b)
            self.assertTrue(math.isclose(turns[-1], span))
