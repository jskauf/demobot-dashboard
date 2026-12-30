import unittest
from wifi_health import parse, rates


class TestWifi(unittest.TestCase):
    def test_wireless(self):
        data = parse("Connected to access point\n\tSSID: Office: Guest\n\tfreq: 5785\n"
                     "signal: -64 dBm\nrx bitrate: 13.5 MBit/s\ntx bitrate: 325.0 MBit/s\n")
        self.assertEqual(data, dict(connected=True, signal=-64, frequency=5785,
                                    ssid='Office: Guest', txLink=325, rxLink=13.5))
        self.assertFalse(parse('Not connected.')['connected'])

    def test_rates(self):
        start = (2., 1200, 2500, 22, "a")
        self.assertEqual(rates(start, (4., 1001200, 202500, 23, "a")),
                         {"tx": 4., "rx": .8, "failed": .5})
        for end in [None, (2., 900, 0, 0, 'a'), (4., 0, 0, 0, 'a'),
                    (40., 2, 2, 0, 'a'), (3., 15000, 20000, 24, 'b')]:
            self.assertEqual(rates(start, end), {})
