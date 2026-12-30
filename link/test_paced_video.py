import unittest
from paced_video import Pacer


class TestDelivery(unittest.TestCase):
    def test_bounded_even_on_total_loss(self):
        p = Pacer(3)
        for k in range(1000):
            if p.ready(k, k/18):
                p.pending[k] = k/18
        self.assertEqual(len(p.pending), 3)
        self.assertEqual(p.level, 0)
        p.ack(900, 70)
        self.assertFalse(p.ready(1001, 70))
        p.ack(0, 70)
        self.assertTrue(p.ready(1001, 70))

    def test_ramp_and_backoff(self):
        p = Pacer(3)
        for i in range(130):
            t = i*.07
            p.pending[i] = t
            p.ack(i, t+.04)
        self.assertEqual(p.level, 3)
        for i in range(4):
            p.pending[i] = 10+i*.07
            p.ack(i, 10+i*.07+.16)
        self.assertEqual(p.level, 2)
        p.pending[10] = 11
        p.ack(10, 11.4)
        self.assertEqual(p.level, 1)
        for i in range(25):
            p.pending[i] = 12+i*.08
            p.ack(i, 12+i*.08+.04)
        self.assertLessEqual(p.level, 1)

    def test_respects_viewer_cap(self):
        for limit in (1,2):
            p = Pacer(limit)
            for i in range(400):
                p.pending[i] = i*.07
                p.ack(i, i*.07+.035)
            self.assertEqual(p.level, limit)
