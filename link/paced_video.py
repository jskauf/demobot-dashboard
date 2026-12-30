"""Read-only, credit-limited BotBox preview. No motor or control bus access.

The Mac returns a frame ID on stdin once the packet is flushed to the viewer.
Only this preview process changes JPEG quality or size. Camera frames, detection
and the controller's clocks remain independent of this clock.
"""
from concurrent.futures import ThreadPoolExecutor
import http.client
import json
import os
import select
import struct
import sys
import time

try:
    import simplejpeg
except ImportError:
    simplejpeg = None


class Pacer:
    # (width, JPEG quality, byte budget per second). Prefer reducing JPEG
    # detail at 360p to losing spatial detail. Keep a last resort for outages.
    MODES = ((320, 39, 165000), (640, 19, 275000), (640, 27, 340000),
             (640, 39, 420000), (960, 35, 735000), (1280, 38, 1180000))
    FPS = 17.5
    WINDOW = 3

    def __init__(self, limit):
        self.limit = limit + 2
        self.mode = 2
        self.pending = {}
        self.good_since = None
        self.cooldown = 0
        self.rtt = None
        self.last_change = -10.
        self.strikes = 0
        self.probe_delay = 4.

    @property
    def level(self):
        return max(1, self.mode - 2) if self.mode else 0

    def slow(self, now):
        self.good_since = None
        if now - self.last_change < .55:
            return
        if self.mode:
            if now - self.last_change < 3:
                self.probe_delay = min(45., self.probe_delay * 2)
            self.mode -= 1
            self.last_change = now
        # A failed HD probe must not strand a healthy connection at 180p.
        self.cooldown = now + (1.5 if self.mode == 0 else self.probe_delay)
        self.strikes = 0

    def ack(self, key, now):
        sent = self.pending.pop(key, None)
        if sent is None:
            return
        delay = now - sent
        self.rtt = delay if self.rtt is None else .8*self.rtt + .2*delay
        self.strikes = self.strikes + 1 if delay > .145 else max(0, self.strikes - 1)
        if delay > .24 or self.strikes >= 3 or self.rtt > .175:
            self.slow(now)
        elif self.rtt < (.068 if self.mode >= 3 else .108) and delay < .16:
            if self.good_since is None:
                self.good_since = now
            dwell = 1.5 if self.mode == 0 else 3.
            if self.mode < self.limit and now >= self.cooldown and now-self.good_since >= dwell:
                self.mode += 1
                self.last_change = now
                self.good_since = now
            if now - self.last_change > 20:
                self.probe_delay = 4.
        else:
            self.good_since = None

    def ready(self, key, now):
        if self.pending and now - min(self.pending.values()) > .18:
            self.slow(now)
        return len(self.pending) < self.WINDOW and key not in self.pending

    def deadline(self, due, now, size=0, cpu=0):
        # One clock for capture and delivery. Carry normal scheduling jitter
        # forward, but never send a burst to catch up after a stall.
        period = 1 / self.FPS
        if self.mode == 0 and self.rtt and self.rtt > .145:
            # Give control traffic room on a link that cannot even carry
            # the emergency resolution at normal cadence.
            period = min(.25, self.rtt)
        return max(due + period, now + period * .8, now + size/self.MODES[self.mode][2],
                   now + cpu/.24)


class Camera:
    """Keep the dashboard's raw JPEG endpoint local to the Pi."""
    def __init__(self):
        self.http = http.client.HTTPConnection('127.0.0.1', 8090, timeout=1.)

    def read(self, previous=0, people=False):
        try:
            self.http.request('GET', '/api/camera.jpg?after=' + str(previous),
                              headers={'X-BotBox-People': '1'} if people else {})
            reply = self.http.getresponse()
            data = reply.read()
            if reply.status != 200 or not data:
                return None
            key = int(reply.getheader('X-Frame-Id'))
            stamp = int(reply.getheader('X-Capture-Ms'))
            if people:
                boxes = json.loads(reply.getheader('X-Person-Boxes', 'null'))
                data = json.dumps(dict(frame=key, stamp=stamp, boxes=boxes),
                                  separators=(',', ':'), allow_nan=False).encode('ascii')
            return key, stamp, data
        except (OSError, ValueError, TypeError, http.client.HTTPException):
            self.http.close()
            return None


class Overlay:
    """One outstanding request, never wait for inference on the video path."""
    def __init__(self):
        self.camera = Camera()
        self.worker = ThreadPoolExecutor(max_workers=1)
        self.pending = None
        self.due = self.last = 0

    def poll(self, key, stamp, now):
        meta = b''
        if self.pending and self.pending.done():
            result = self.pending.result()
            if result:
                fid, captured, boxes = result
                if self.last < fid <= key and 0 <= stamp-captured <= 200 and len(boxes) < 65536:
                    self.last, meta = fid, boxes
            self.pending = None
        if self.pending is None and now >= self.due:
            self.pending = self.worker.submit(self.camera.read, self.last, True)
            self.due = now + .15
        return struct.pack('!H', len(meta)) + meta


def encode(raw, mode):
    width, quality, _ = Pacer.MODES[mode]
    height = width * 9 // 16
    if simplejpeg is not None:
        pixels = simplejpeg.decode_jpeg(raw, min_width=width, min_height=height,
                                        fastdct=True, fastupsample=True)
        if pixels.shape[:2] == (height, width):
            return simplejpeg.encode_jpeg(pixels, quality=quality,
                                          colorsubsampling='420', fastdct=True)
    from io import BytesIO
    from PIL import Image
    with Image.open(BytesIO(raw)) as image:
        image.draft('RGB', (width, height))
        out = BytesIO()
        image.resize((width, height), Image.Resampling.BILINEAR).save(out, 'JPEG', quality=quality)
        return out.getvalue()


def wait_for_slot(pace, buf, due):
    # Service ACKs as they arrive rather than rounding latency up by a frame.
    while select.select([0], [], [], max(0, due - time.monotonic()))[0]:
        data = os.read(0, 1024)
        if not data:
            return False
        buf.extend(data)
        while len(buf) >= 4:
            pace.ack(struct.unpack_from('!I', buf)[0], time.monotonic())
            del buf[:4]
    return True


def run(limit, people):
    pace, camera = Pacer(limit), Camera()
    overlay = Overlay() if people else None
    buf = bytearray()
    previous = 0
    due = time.monotonic()
    while wait_for_slot(pace, buf, due):
        now = time.monotonic()
        if not pace.ready(None, now):
            due = pace.deadline(due, now)
            continue
        cpu = time.thread_time()
        frame = camera.read(previous)
        if not frame:
            due = pace.deadline(due, now)
            continue
        key, stamp, raw = frame
        if key == previous or key in pace.pending or time.time()*1000 - stamp > 200:
            due = pace.deadline(due, now)
            continue
        previous = key
        try:
            jpeg = encode(raw, pace.mode)
        except (OSError, ValueError, RuntimeError):
            due = pace.deadline(due, now)
            continue
        meta = overlay.poll(key, stamp, now) if overlay else b''
        size = 8 + len(meta) + len(jpeg)
        due = pace.deadline(due, now, size, time.thread_time()-cpu)
        if size > 1_000_000 or time.time()*1000 - stamp > 200:
            continue
        pace.pending[key] = time.monotonic()
        sys.stdout.buffer.write(struct.pack('!IId', key, size, stamp) + meta + jpeg)
        sys.stdout.buffer.flush()


if __name__ == '__main__':
    os.nice(5)
    run(int(sys.argv[1]), sys.argv[2] == '1')
