import base64
from io import BytesIO
import json
from pathlib import Path
import threading
import time
import unittest

from PIL import Image
from voice_wiggle import WakeWiggle


class WakeWiggleTest(unittest.TestCase):
    def setUp(self):
        self.layout = json.loads(Path(__file__).with_name('geometry.json').read_text())
        self.tile = {'resolution': .02, 'origin': [-1., -1., 0.]}
        self.map_color(177)
        self.drive = {'armed': True, 'online': True, 'level': 0, 'rpm': [0, 0]}
        self.near = False
        self.moves = []
        self.job = WakeWiggle(threading.RLock(), lambda: True, self.inputs, self.send)

    def map_color(self, red):
        out = BytesIO()
        Image.new('RGB', (100, 100), (red, 0, 0)).save(out, format='PNG')
        self.tile['png'] = base64.b64encode(out.getvalue())

    def inputs(self):
        now = time.time()
        lidar = {'stamp': now, 'points': [[a, .30 if self.near else 2., 20] for a in range(-35, 35)]}
        data = {'ros': {'online': True}, 'drive': {**self.drive, 'rpm_stamp_ms': now*1000}, 'lidar': lidar,
                'mapping': {'wheels_online': True, 'id': 1, 'reset': {'pending': False}, 'pose': [0, 0, 0],
                            'pose_stamp_ms': now*1000, 'pose_received_ms': now*1000}}
        return data, (1, self.tile), self.layout

    def send(self, v, w):
        self.moves.append((v,w))
        return 200, {'armed': True, 'mine': True}

    def test_wake_pivots_both_directions_and_finishes_at_zero(self):
        self.assertIn('complete', self.job.run())
        self.assertTrue(all(v == 0 for v, w in self.moves))
        self.assertTrue({.24, -.24}.issubset({w for v, w in self.moves}))
        self.assertEqual(self.moves[-1], (0, 0))

    def test_unarmed_busy_or_blocked_wake_does_not_move(self):
        self.drive['armed'] = False
        self.job.run()
        self.drive.update(armed=True, rpm=[3, 3])
        self.job.run()
        self.drive['rpm'] = [0, 0]
        self.near = True
        self.job.run()
        self.near = False
        self.map_color(18)
        self.job.run()
        self.assertFalse(self.moves)

    def test_cancel_fences_future_commands(self):
        pulse = threading.Event()
        def send(v, w):
            result = self.send(v, w)
            pulse.set()
            return result
        self.job.send = send
        worker = threading.Thread(target=self.job.run)
        worker.start()
        self.assertTrue(pulse.wait(2))
        self.job.cancel()
        count = len(self.moves)
        worker.join(2)
        self.assertEqual(len(self.moves), count)
        self.assertEqual(self.moves[-1], (0, 0))


if __name__ == '__main__':
    unittest.main()
