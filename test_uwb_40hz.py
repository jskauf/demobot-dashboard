from unittest import TestCase
from unittest.mock import patch
from uwb import Ranges, HISTORY_MS

class Radio40Hz(TestCase):
    def test_full_chart_incremental_and_follow(self):
        u = Ranges()
        with patch('uwb.now_ms', new=lambda: t):
            t = 0
            self.assertEqual(u.latest_for_follow()['rows'], [])
            for i in (1, 2):
                u.link(i, True)
            for b in range(13600):
                for i in (1, 2):
                    t = b * 25 + 2 * (i-1)
                    u.record(i, (b, b, 60 if b == 13585 else 220, 'SUCCESS'))
            s = u.snapshot()
            self.assertGreaterEqual(len(s['rows']), 26400)
            self.assertEqual(s['rows'][0][0], t - HISTORY_MS)
            self.assertEqual(u.snapshot(s['epoch'],s['cursor'])['rows'], [])
            self.assertEqual(u.snapshot(s['epoch'],s['cursor']-12000)['rows'], s['rows'][-12000:])
            self.assertTrue(u.snapshot(s['epoch'],1)['reset'])
            tail = u.latest_for_follow()['rows']
            self.assertEqual(tail, s['rows'][-96:])
            self.assertIn(60, [r[3] for r in tail if t-r[0]<380])
            t += 1600
            u.record(1,(13601,13601,170,'SUCCESS'))
            self.assertEqual(len(u.latest_for_follow()['rows']),1)
