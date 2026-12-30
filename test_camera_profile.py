"""Fake stream, camera controls and elapsed time. No camera or drive required."""
from io import BytesIO
import subprocess
import unittest
from unittest.mock import patch

from PIL import Image
import camera_profile as profile


def picture(value):
    out = BytesIO()
    Image.new('RGB', (160, 90), (value,)*3).save(out, 'JPEG')
    return out.getvalue()


NORMAL = picture(145)
BRIGHT = picture(246)
LOCK = ['auto_exposure=1', 'exposure_time_absolute=83']
PROFILE = ['power_line_frequency=2', 'auto_exposure=3', *LOCK]


class StartupProfile(unittest.TestCase):
    def setUp(self):
        self.now = 0.
        self.drive = dict(armed=False, rpm=[0, 0], online=True)
        self.frame = lambda: (int(self.now*30)+1, NORMAL)
        self.writes = []
        self.times = []
        self.change = lambda: None

    def sample(self, key, age):
        if key == 'drive_status':
            return 1, dict({'rpm_stamp_ms':int((100+self.now)*1000)}, **self.drive) if self.drive else None
        self.assertEqual(key, 'camera')
        return self.frame()

    def configure(self, device, setting):
        self.writes.append(setting)
        self.times.append(self.now)

    def wait(self, seconds):
        self.assertGreater(seconds, 0.)
        self.now += seconds
        self.change()
        return self.is_set()

    def is_set(self):
        return self.now >= self.end

    def run_for(self, seconds=10):
        self.end = seconds
        with patch.object(profile, 'configure', side_effect=self.configure), \
                patch.object(profile.time,'monotonic',side_effect=lambda:self.now), \
                patch.object(profile.time,'time',side_effect=lambda:100+self.now):
            profile.warm_up('/fake', self.sample, self)

    def test_valid_live_frames_meter_before_lock(self):
        self.run_for(90)
        self.assertEqual(self.writes, PROFILE)
        self.assertGreaterEqual(self.times[0], .75)
        self.assertAlmostEqual(self.times[2]-self.times[1], 1.5)

    def test_skip_when_unavailable_armed_or_moving(self):
        for value in [None, dict(armed=True), dict(driver='web'), dict(rpm=[1,0]),
                      dict(rpm_stamp_ms=1), dict(follow_active=True), dict(online=False), dict(fault=1)]:
            with self.subTest(value=value), patch.object(self,'drive', None if value is None else dict(self.drive,**value)):
                self.now=0
                self.run_for()
                self.assertEqual([], self.writes)

    def test_missing_frozen_or_corrupt_image_is_not_evidence(self):
        for frame in [(0,None),(17,BRIGHT),(20,b'bad')]:
            self.now=0
            self.frame=lambda:frame
            self.run_for()
            self.assertFalse(self.writes)

    def test_interrupt_restores_lock(self):
        self.run_for(1.2)
        self.assertEqual(self.writes, PROFILE)

    def test_arming_during_warmup_restores_lock_immediately(self):
        self.change=lambda:self.drive.update(armed=len(self.writes)>=2)
        self.run_for()
        self.assertEqual(self.writes, PROFILE)
        self.assertAlmostEqual(self.times[2]-self.times[1], .1)

    def test_delayed_parked_state_after_boot(self):
        self.change=lambda:self.drive.update(armed=self.now<10)
        self.run_for(18)
        self.assertEqual(self.writes, PROFILE)
        self.assertGreaterEqual(self.times[0],10)

    def test_washed_out_then_recovers(self):
        self.frame=lambda:(int(self.now*30), BRIGHT if len(self.writes)<8 else NORMAL)
        self.run_for(45)
        self.assertEqual(self.writes, PROFILE*2)
        self.assertGreaterEqual(self.times[4]-self.times[3],2)

    def test_lighting_change_later_and_transient_flash(self):
        self.frame=lambda:(int(self.now*30), BRIGHT if 7.7<self.now<8.1 or (self.now>30 and len(self.writes)<8) else NORMAL)
        self.run_for(50)
        self.assertEqual(self.writes, PROFILE*2)
        self.assertGreater(self.times[4],30)

    def test_bright_wall_backs_off(self):
        self.frame=lambda:(int(self.now*30), BRIGHT)
        self.run_for(65)
        self.assertEqual(self.writes, PROFILE*3)

    def test_ioctl_error_restores_manual_and_retries(self):
        write = self.configure
        def fail_once(device, setting):
            write(device, setting)
            if len(self.writes)==2:
                raise subprocess.TimeoutExpired('v4l2-ctl',1)
        self.configure=fail_once
        self.run_for()
        self.assertEqual(self.writes[-4:],PROFILE)
        self.assertEqual(self.writes[2:4],LOCK)

    def test_no_re_metering_while_armed(self):
        self.change=lambda:self.drive.update(armed=self.now>=5)
        self.frame=lambda:(int(self.now*30), NORMAL if self.now<5 else BRIGHT)
        self.run_for(65)
        self.assertEqual(self.writes, PROFILE)
