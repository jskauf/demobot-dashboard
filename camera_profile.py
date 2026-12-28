"""Initialize the UC684 once after its MJPEG stream starts."""

import subprocess
import time


def configure(device, setting):
    subprocess.run(['/usr/bin/v4l2-ctl', '-d', device, '-c', setting],
                   check=True, timeout=1, stdout=subprocess.DEVNULL)


def warm_up(device, sample, cancelled):
    # A USB-add rule can report the right shutter before the stream has
    # metered a single frame. Let the sensor meter under the real lighting,
    # then lock 1/120 s to suppress bands. Never run in the frame reader.
    def parked():
        drive = sample('drive_status', .35)[1]
        if not drive or not drive.get('online') or not drive.get('rpm_stamp_ms'):
            return None
        return (drive.get('armed') is False and
                not any(drive.get(k) for k in ('driver', 'follow_active', 'fault')) and
                drive.get('rpm') == [0, 0] and
                0 <= time.time()*1000 - (drive.get('rpm_stamp_ms') or 0) < 500)

    try:
        # The camera and drive status threads may start in either order.
        for _ in range(50):
            if cancelled.wait(.1):
                return
            ready = parked()
            if ready is not None:
                break
        if not ready or not sample('camera', .3)[0]:
            print('Camera setup skipped: need a parked drive and live frames', flush=True)
            return
        configure(device, 'power_line_frequency=2')
        if cancelled.is_set() or not parked():
            return
        try:
            configure(device, 'auto_exposure=3')
            for _ in range(15):
                if cancelled.wait(.1) or not parked() or not sample('camera', .3)[0]:
                    break
        finally:
            configure(device, 'auto_exposure=1')
            configure(device, 'exposure_time_absolute=83')
        print('Camera locked at 8.3 ms, 60 Hz after stream startup', flush=True)
    except (OSError, subprocess.SubprocessError) as error:
        print(f'Camera exposure setup failed: {error}', flush=True)
