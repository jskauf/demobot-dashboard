"""Person detection is opt-in per camera request and cannot delay drive commands."""
import unittest
from unittest.mock import patch
from person_detector import People, person_boxes


class DetectorTest(unittest.TestCase):
    def test_letterbox(self):
        rows = [[140/640, .25, 500/640, .5, .81], [0, 0, 1, 1, .53]]
        self.assertEqual(person_boxes(rows, 640, 360, 0, 140),
                         [[.25, 0, .5, 1, .81], [0, 0, 1, 1, .53]])

    def test_padding_low_scores_and_invalid_boxes(self):
        rows = [[.1, .1, .2, .5, .65], [0, 0, 1, 1, .49], [0, 0, 1, 1, float('nan')], [0, .4, .5, .3, .9]]
        self.assertEqual(person_boxes(rows, 640, 360, 0, 140), [])

    def test_fail_open_video_when_worker_not_available(self):
        detector = People()
        with patch.object(detector, '_open', side_effect=OSError('offline')) as start:
            self.assertEqual(detector.boxes(b'image'), b'null')
            self.assertEqual(detector.boxes(b'image'), b'null')
            self.assertEqual(start.call_count,1)
        detector.close()


if __name__ == '__main__':
    unittest.main()
