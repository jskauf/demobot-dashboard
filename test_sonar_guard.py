"""Check near-obstacle handling without operating the motors."""
import json
from pathlib import Path
import unittest
from unittest.mock import patch

import dashboard as d


class SonarGuardTest(unittest.TestCase):
    def setUp(self):
        d.robot_geometry = json.loads(Path(__file__).with_name('geometry.json').read_text())
        d.sonar_stops.clear()
        d.sonar_blocked_channel = None
        d.samples.clear()
        d.last_web_motion = (0, 0, 0)
        self.motor = self.enterContext(patch.object(d, 'botdrive', return_value=(200, {'armed': True, 'mine': True})))

    def command(self, v, w=0):
        return d.forward_motion({'id': 'testonly', 'v': v, 'w': w})[0]

    def test_sensor_five_retreat_and_rotation(self):
        d.sonar_stops.add(4)
        self.assertEqual(self.command(1), 200)
        self.assertEqual(self.command(-1), 409)
        self.assertEqual(self.motor.call_args.args[1]['v'], 0)
        self.assertEqual(self.command(0, 1), 409)
        self.assertEqual(self.command(0, -1), 200)
        self.assertEqual(self.command(1), 200)
        self.assertEqual(d.sample('ultrasonic_stop')[1], '')

    def test_front_and_rear_and_stop(self):
        for channel in range(5):
            d.sonar_stops.clear()
            d.sonar_stops.add(channel)
            self.assertEqual(self.command(1), 409 if channel < 3 else 200)
            self.assertEqual(self.command(-1), 200 if channel < 3 else 409)
        d.sonar_stops.update([1, 4])
        self.assertEqual(self.command(1), 409)
        self.assertEqual(self.command(-1), 409)
        self.assertEqual(self.command(0), 200)

    def test_new_echo_during_command(self):
        for speed in (1, -1):
            d.sonar_stops.clear()
            self.command(speed)
            self.motor.reset_mock()
            close = {'state': 'live', 'meters': .10}
            with patch.object(d, 'read_range', return_value=close):
                d.check_sonar_stop(None, 4, close)
            self.assertEqual(self.motor.called, speed < 0)
            if speed < 0:
                self.motor.assert_called_once_with('/stop', {})

    def test_rpm_and_confirmation(self):
        close = {'state': 'live', 'meters': .099}
        clear = {'state': 'live', 'meters': .101}
        with patch.object(d, 'read_range', return_value=clear):
            d.check_sonar_stop(None, 4, close)
        self.assertFalse(d.sonar_stops)
        d.sonar_stops.add(4)
        d.stop_approach({'armed': True, 'rpm': [20, 20]})
        self.motor.assert_not_called()
        d.stop_approach({'armed': True, 'rpm': [-20, -20]})
        self.motor.assert_called_once_with('/stop', {})
        d.check_sonar_stop(None, 4, clear)
        self.assertFalse(d.sonar_stops)
