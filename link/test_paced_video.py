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


class TestAdaptivePreview(unittest.TestCase):
    def test_quality_reduces_before_resolution(self):
        p = Pacer(3)
        old = p.MODES[p.mode]
        p.slow(1.)
        self.assertEqual(p.MODES[p.mode][0], 640)
        self.assertLess(p.MODES[p.mode][1], old[1])
        p.slow(1.1)
        self.assertEqual(p.level, 1)
        p.slow(2.)
        self.assertEqual(p.level, 0)

    def test_deadline_skips_stalls_without_bursts(self):
        p = Pacer(3)
        self.assertAlmostEqual(p.deadline(0, .004), 1/p.FPS)
        self.assertGreaterEqual(p.deadline(.05, .45), .45+.8/p.FPS)
        self.assertGreaterEqual(p.deadline(0, 0, cpu=.036), .15)
        self.assertGreaterEqual(p.deadline(0, 0, size=68000), .2)
        p.mode, p.rtt = 0, .3
        self.assertEqual(p.deadline(0, 0), .25)

    def test_recovery_from_a_failed_hd_probe(self):
        p = Pacer(3)
        p.mode, p.probe_delay = 1, 45
        p.slow(1.)
        for i in range(30):
            sent = 1.1 + i*.06
            p.pending[i] = sent
            p.ack(i, sent+.05)
        self.assertEqual(p.level, 1)

    def test_constrained_path(self):
        # Representative byte counts for each JPEG mode, a 42 ms base
        # round trip, and a serial bottleneck. No camera or motors needed.
        for mbps in (2.5, 4, 6, 12):
            p = Pacer(3)
            now = link_free = 0.
            pending, frames = [], []
            while now < 30:
                while pending and pending[0][0] <= now:
                    ack, key = pending.pop(0)
                    p.ack(key, ack)
                size = 0
                if p.ready(None, now):
                    size = (7400, 14200, 17200, 21300, 37800, 61800)[p.mode]
                    link_free = max(now, link_free) + size*8/mbps/1e6
                    pending.append((link_free+.042, now))
                    p.pending[now] = now
                    frames.append(p.MODES[p.mode][0])
                self.assertLessEqual(len(p.pending), 3)
                now = p.deadline(now, now, size)
            self.assertGreaterEqual(min(frames), 640)
            self.assertTrue(15 <= len(frames)/30 <= 20)
