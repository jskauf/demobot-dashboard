"""Run the isolated position sampler with generated maps and no motor interface."""
import os
import threading
import time
import unittest
from unittest.mock import Mock, patch

from adaptive_floor import vetted_preview
from map_matching import prepare_map
from position_worker import PositionMonitor
from test_adaptive_floor import tile
from test_live_position import packet


class IsolationTests(unittest.TestCase):
    def setUp(self):
        self.key = ('bridge', 'floor', 1)
        self.seq = 0
        self.observed = []
        self.monitor = PositionMonitor(lambda:self.key, self.snapshot, lambda _:tile(),
            lambda k,d:self.observed.append((k,d)), scan_event=threading.Event(),
            extension_loader=lambda _:tile(True))
        self.monitor.stop = threading.Event()
        self.addCleanup(self.monitor._close)

    def snapshot(self):
        self.seq += 1
        return packet(time.time()-.06,self.seq)

    def test_separate_process_ordered_frames_and_save(self):
        m = self.monitor
        for _ in range(3):
            m._sample()
        self.assertNotEqual(m.child.pid,os.getpid())
        self.assertEqual([d['scan_id'] for k,d in self.observed],[1,2,3])
        saved,cells = m.freeze_extension('floor','bridge')
        self.assertEqual(vetted_preview(tile(),saved,cells),vetted_preview(tile(),prepare_map(saved),cells))
        self.assertIsNone(m.freeze_extension('other','bridge'))
        self.key = None
        m._sample()
        self.assertIsNone(m.freeze_extension('floor','bridge'))
        self.key = ('bridge','floor',2)
        m._sample()
        self.assertEqual(self.observed[-1][0], self.key)
        self.assertEqual(self.observed[-1][1]['scan_id'],4)

    def test_late_context_and_stale_scan_never_confirm_or_freeze(self):
        m = self.monitor
        m._sample()
        def reset():
            self.key = ('bridge','next',2)
            return self.snapshot()
        m.snapshot = reset
        m._sample()
        self.assertEqual(len(self.observed),1)
        m.snapshot = lambda:packet(time.time()-1,123)
        m._sample()
        self.assertFalse(self.observed[-1][1]['confirmed'])
        self.assertEqual(self.observed[-1][1]['state'],'unavailable')
        self.assertIsNone(m.freeze_extension('next','bridge'))

    def test_failure_discards_session_and_never_clears_a_drift_latch(self):
        m = self.monitor
        m._sample()
        m.drift = True
        m._close()
        m._unavailable(self.key)
        self.assertTrue(self.observed[-1][1]['drift'])
        self.assertIsNone(m.freeze_extension('floor','bridge'))
        m._sample()
        self.assertTrue(self.observed[-1][1]['drift'])
        self.assertFalse(self.observed[-1][1]['confirmed'])
