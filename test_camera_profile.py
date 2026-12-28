"""No camera or drive hardware is used by these tests."""
import time
import unittest
from unittest.mock import Mock, patch

from camera_profile import warm_up


class StartupProfile(unittest.TestCase):
    def setUp(self):
        self.drive = dict(armed=False, rpm=[0, 0], online=True, rpm_stamp_ms=time.time()*1000)
        self.frame = 1
        self.stop = Mock()
        self.stop.wait.return_value = self.stop.is_set.return_value = False
        self.writes = []
        self.profile = ['power_line_frequency=2', 'auto_exposure=3',
                        'auto_exposure=1', 'exposure_time_absolute=83']

    def sample(self, key, age):
        if key == 'drive_status':
            return 1, self.drive
        return self.frame, b'image'

    def apply(self):
        with patch('camera_profile.configure', side_effect=lambda _, x:self.writes.append(x)):
            warm_up('/test', self.sample, self.stop)

    def test_valid_live_frames_meter_before_lock(self):
        self.apply()
        self.assertEqual(self.profile, self.writes)
        self.assertEqual(16, self.stop.wait.call_count)

    def test_skip_when_unavailable_armed_or_moving(self):
        for value in [None, dict(armed=True), dict(driver='web'), dict(rpm=[1,0]),
                      dict(rpm_stamp_ms=0), dict(follow_active=True), dict(online=False)]:
            with self.subTest(value=value), patch.object(self, 'drive', None if value is None else dict(self.drive,**value)):
                self.apply()
                self.assertEqual([], self.writes)
        self.frame = 0
        self.apply()
        self.assertEqual([], self.writes)

    def test_interrupt_restores_lock(self):
        self.stop.wait.side_effect = [False, True]
        self.apply()
        self.assertEqual(self.profile, self.writes)

    def test_arming_during_warmup_restores_lock_immediately(self):
        def wait(_):
            if len(self.writes) >= 2:
                self.drive['armed'] = True
            return False
        self.stop.wait.side_effect = wait
        self.apply()
        self.assertEqual(2, self.stop.wait.call_count)
        self.assertEqual(self.profile, self.writes)
