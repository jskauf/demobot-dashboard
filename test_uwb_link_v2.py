import unittest
from unittest.mock import patch

from uwb import Ranges


class LinkTest(unittest.TestCase):
    def test_preserve_history_across_replug_with_fresh_link_generation(self):
        radio = Ranges()
        with patch("uwb.now_ms", return_value=1000):
            radio.link(1, True)
            radio.link(2, True)
            radio.record(1, (1, 42, 111, "SUCCESS"))
            radio.record(2, (1, 42, 147, "SUCCESS"))
            before = radio.snapshot()
        with patch("uwb.now_ms", return_value=1040):
            radio.link(1, False)
            after = radio.snapshot()
            self.assertEqual(after["online"], [2])
            self.assertEqual(after["rows"], before["rows"])
            self.assertGreater(after["link_generation"], before["link_generation"])
            self.assertEqual(after["link_since"][1], 1040)
        with patch("uwb.now_ms", return_value=1200):
            radio.link(1, True)
            back = radio.snapshot(before["epoch"], before["cursor"])
            self.assertEqual(back["link_since"][1], 1200)
            self.assertGreater(back["link_generation"], after["link_generation"])
            self.assertNotIn(1, back["latest"])
            self.assertEqual(back["rows"], [])
            self.assertEqual(back["online"], [1, 2])
            self.assertEqual(back["epoch"], before["epoch"])


if __name__ == "__main__":
    unittest.main()
