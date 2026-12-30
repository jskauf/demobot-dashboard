"""Meter the UC684 under live lighting and verify the picture while parked."""

from io import BytesIO
import subprocess
import time

from PIL import Image


# The UC684 can report the correct shutter while most of the image is near
# white. Check the JPEG itself, off the frame reader and only while parked.
WASHED_OUT = .40
CHECK_SECONDS = 5.
RETRY_SECONDS = (2., 10., 60., 300.)


def highlights(jpeg):
    """Fraction near white in an inexpensive 1/8-scale luminance decode."""
    try:
        with Image.open(BytesIO(jpeg)) as image:
            image.draft('L', (1, 1))
            hist = image.convert('L').histogram()
            return sum(hist[240:]) / sum(hist)
    except (OSError, ValueError, TypeError, Image.DecompressionBombError):
        return None


def configure(device, setting):
    subprocess.run(['/usr/bin/v4l2-ctl', '-d', device, '-c', setting],
                   check=True, timeout=1, stdout=subprocess.DEVNULL)


def parked(sample):
    drive = sample('drive_status', .35)[1]
    return bool(drive and drive.get('online') and drive.get('rpm_stamp_ms') and
                drive.get('armed') is False and
                not any(drive.get(k) for k in ('driver', 'follow_active', 'fault')) and
                drive.get('rpm') == [0, 0] and
                0 <= time.time()*1000 - drive['rpm_stamp_ms'] < 500)


def lock_shutter(device):
    configure(device, 'auto_exposure=1')
    configure(device, 'exposure_time_absolute=83')


def meter(device, sample, cancelled):
    configure(device, 'power_line_frequency=2')
    if cancelled.is_set() or not parked(sample):
        return False
    try:
        configure(device, 'auto_exposure=3')
        for _ in range(15):
            if cancelled.wait(.1) or not parked(sample) or not sample('camera', .3)[0]:
                return False
        return True
    finally:
        # Never leave automatic exposure running after a camera cancellation,
        # a drive state change or an error in the metering window.
        lock_shutter(device)


def warm_up(device, sample, cancelled):
    # This thread belongs to one camera stream. Its event is set on stream
    # exit, including USB disconnect and frame rate fallback.
    initial = True
    verifying = False
    previous = None
    streak = attempts = 0
    due = 0.
    delay = .25
    while not cancelled.wait(delay):
        delay = .25
        if not parked(sample):
            streak = 0
            delay = 1.
            continue
        frame, jpeg = sample('camera', .3)
        if not frame or frame == previous:
            streak = 0
            continue
        previous = frame
        fraction = highlights(jpeg)
        if fraction is None:
            streak = 0
            continue

        # Require three distinct, decodable frames before metering. After
        # startup, a passing light or a single bright frame cannot trigger it.
        if not initial and fraction < WASHED_OUT:
            if verifying:
                print(f'Camera picture checked: {fraction:.1%} near white', flush=True)
            streak = attempts = 0
            verifying = False
            due = 0.
            delay = CHECK_SECONDS
            continue
        streak += 1
        if streak < 3:
            continue
        if time.monotonic() < due:
            delay = min(CHECK_SECONDS, due - time.monotonic())
            delay = max(.25, delay)
            continue
        if cancelled.is_set() or not parked(sample):
            streak = 0
            continue
        if not initial:
            print(f'Camera {fraction:.1%} near white, re-metering while parked', flush=True)
        streak = 0
        try:
            completed = meter(device, sample, cancelled)
        except (OSError, subprocess.SubprocessError) as error:
            print(f'Camera exposure setup failed: {error}', flush=True)
            try:
                lock_shutter(device)
            except (OSError, subprocess.SubprocessError) as restore:
                print(f'Camera shutter restore failed: {restore}', flush=True)
            completed = False
        if cancelled.is_set():
            return
        if completed:
            initial = False
            verifying = True
            print('Camera locked at 8.3 ms, 60 Hz; checking live frames', flush=True)
        # Let pre-lock frames drain. Back off if a white wall fills the
        # view or a device fault persists. Never spin on a failed ioctl.
        due = time.monotonic() + RETRY_SECONDS[min(attempts, len(RETRY_SECONDS)-1)]
        attempts += 1
        delay = .5
