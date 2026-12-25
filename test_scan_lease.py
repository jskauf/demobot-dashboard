"""Offline regression tests for dashboard scan heartbeats during Stop."""
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import sys
import threading
import unittest
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parent))
import map_sweep as sweep


class ScanLease(unittest.TestCase):
    def setUp(self):
        self.now = 100.
        clock = patch.object(sweep, 'time')
        clock.start().monotonic.side_effect = lambda: self.now
        self.addCleanup(clock.stop)
        self.lock = threading.RLock()
        self.drive = Mock()
        self.send = Mock()
        self.scan = sweep.MapSweep(self.lock, Mock(), self.drive, self.send, Mock())
        self.key = 'a'*32
        with self.lock:
            self.scan.request(self.key)

    def test_live_heartbeat_during_four_stop_attempts(self):
        # Simulate three 220 ms confirmation timeouts and one eventual
        # success. The drive lock must remain held, without stalling beats.
        original = self.scan.deadline
        self.now += .18
        self.scan.started = True
        with ThreadPoolExecutor(max_workers=1) as pool:
            def heartbeat():
                if self.lock.acquire(blocking=False):
                    self.lock.release()
                    self.fail("Stop must serialize motor access")
                return self.scan.beat(self.key)

            def stop(path, args):
                self.assertEqual((path, args), ('/stop', {}))
                self.now += .22 if self.drive.call_count < 4 else .13
                self.assertTrue(pool.submit(heartbeat).result(timeout=1))
                if self.drive.call_count < 4:
                    return 503, {}
                return 200, dict(online=True, armed=False, rpm=[0, 0])

            self.drive.side_effect = stop
            self.scan._stop()
        self.assertEqual(self.drive.call_count, 4)
        self.assertGreater(self.now, original)
        self.assertFalse(self.scan.started)
        self.scan.check()
        self.send.assert_not_called()

    def test_cancel_rejects_heartbeat_during_stop(self):
        self.scan.started = True
        self.scan.searching = True
        with ThreadPoolExecutor(max_workers=1) as pool:
            def stop(path, args):
                self.assertEqual(path, '/stop')
                self.assertFalse(pool.submit(self.scan.beat, self.key).result(timeout=1))
                return 200, dict(online=True, armed=False, rpm=[0, 0])
            self.drive.side_effect = stop
            self.scan.cancel()
        self.assertFalse(self.scan.started)
        self.assertFalse(self.scan.searching)
        self.assertFalse(self.scan.beat(self.key))
        with self.assertRaises(sweep.NeedsSeed):
            self.scan.check()

    def test_expired_heartbeat_never_revives(self):
        deadline = self.scan.deadline
        for self.now in (deadline, deadline+1):
            self.assertFalse(self.scan.beat(self.key))
            self.assertEqual(self.scan.deadline, deadline)
            with self.assertRaises(sweep.NeedsSeed):
                self.scan.check()

    def test_wrong_key_cannot_renew(self):
        deadline = self.scan.deadline
        self.now += .2
        self.assertFalse(self.scan.beat('b'*32))
        self.assertEqual(self.scan.deadline, deadline)
        self.assertTrue(self.scan.beat(self.key))
        self.assertGreater(self.scan.deadline, deadline)

    def test_cancel_before_motion_is_idempotent(self):
        self.scan.cancel()
        self.scan.cancel()
        self.assertFalse(self.scan.beat(self.key))
        self.drive.assert_not_called()
        self.send.assert_not_called()


if __name__ == '__main__':
    unittest.main()
