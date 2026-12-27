"""One outstanding ping. Only insert an extra rear poll in straight reverse."""

MAX_AGE = .950  # seconds, also the reverse controller's renewed packet limit
SLOT = .150     # 120 ms conversion plus mux, I/O and scheduling margin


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

    def extra(self, now, motion, status, blocked):
        stamp, linear, yaw = motion
        if (not self.healthy or blocked or not 0 <= now - stamp <= .5
                or not linear < 0 or yaw != 0 or not status
                or not status.get('armed') or not status.get('online')
                or status.get('estop') or status.get('fault')):
            return False
        wheels = status.get('rpm')
        if not isinstance(wheels, (list, tuple)) or len(wheels) != 2 or not all(
                isinstance(w, (int, float)) and w <= 0 for w in wheels):
            return False
        # Reversal adds the missing rear poll between front 2 and front 0.
        # Each rear then repeats every four slots, each front every six.
        # Budget through each channel's *next* completion, including a full
        # extra conversion. A stall cannot make a stale packet look fresh.
        slots_until_refresh = {self.rear: 1, 0: 2, 7 - self.rear: 3, 1: 4, 2: 6}
        return all(c in self.finished and 0 <= now - self.finished[c] <= MAX_AGE - n * SLOT
                   for c, n in slots_until_refresh.items())
