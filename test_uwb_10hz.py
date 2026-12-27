import unittest
from unittest.mock import patch
from uwb import Ranges, HISTORY_MS


class RadioTenHz(unittest.TestCase):
    def test_full_window_history_incremental_and_follow(self):
        readings = Ranges()
        with patch('uwb.now_ms') as now:
            now.return_value = 0
            for board in (1,2):
                readings.link(board, True)
            for i in range(3400):
                for board in (1,2):
                    now.return_value = 100*i+2*(board-1)
                    readings.record(board, (i, i, i+board, 'SUCCESS'))
            snap = readings.snapshot()
            self.assertGreaterEqual(len(snap['rows']), 6600)
            self.assertEqual(snap['now']-snap['rows'][0][0], HISTORY_MS)
            tail = readings.snapshot(snap['epoch'], snap['cursor']-2)
            self.assertFalse(tail['reset'])
            self.assertEqual(tail['rows'], snap['rows'][-2:])
            self.assertEqual(readings.latest_for_follow()['rows'], snap['rows'][-24:])
