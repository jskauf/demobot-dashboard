"""Serial ultrasound acquisition with one optional directional ping per sweep."""
import math

FIRST_CHECK = .060
BUSY_RETRY = .006
BUSY_TIMEOUT = .320

MAX_AGE = .950  # seconds, also the reverse controller's renewed packet limit
SLOT = .150     # Keep headroom for slow echoes, mux I/O and scheduling jitter.


class SonarSchedule:
    def __init__(self):
        self.rear = 3
        self.finished = {}
        self.healthy = True

    def sweep(self):
        # Preserve the usual 0,3,1,4,2 stagger. Continue alternating the rear
        # branches across direction changes, even after an optional sixth ping.
        self.healthy = True
        for front in (0, 1):
            yield front
            yield self.next_rear()
        yield 2

    def next_rear(self):
        channel = self.rear
        self.rear = 7 - channel
        return channel

    def complete(self, channel, started, now, reading):
        self.finished[channel] = now
        if (now - started > SLOT or reading['state'] == 'unavailable'
                or reading['state'] == 'no_echo' or reading.get('limit') == 'near'):
            self.healthy = False

    def extra_channel(self, now, motion, status, blocked, wheel_track=None):
        """Return one optional channel after a complete sweep, or None."""
        stamp, linear, yaw = motion
        if (not self.healthy or blocked or not 0 <= now - stamp <= .5
                or not status or not status.get('armed') or not status.get('online')
                or status.get('estop') or status.get('fault')):
            return None
        wheels = status.get('rpm')
        if not isinstance(wheels, (list, tuple)) or len(wheels) != 2 or not all(
                type(w) in (int, float) and math.isfinite(w) for w in wheels):
            return None

        if linear < 0 and yaw == 0 and max(wheels) <= 0:
            # Keep alternating the rear branches across direction changes.
            extra = self.rear
            following = (0, 7 - self.rear, 1, self.rear, 2)
        elif (min(wheels) > 0 and wheel_track and wheel_track > 0
              and linear > abs(yaw) * wheel_track / 2):
            # Both measured and requested wheels are advancing. This also
            # covers small steering corrections, but excludes a pivot.
            extra = 1
            following = (0, self.rear, 1, 7 - self.rear, 2)
        else:
            return None

        # Budget until each channel's next completion, including the extra.
        # Never allow a faster first check to relax the freshness deadline.
        for n, channel in enumerate((extra,) + following, 1):
            if channel == extra and n > 1:
                continue
            if (channel not in self.finished or
                    not 0 <= now - self.finished[channel] <= MAX_AGE - n * SLOT):
                return None
        return self.next_rear() if extra == self.rear else extra
