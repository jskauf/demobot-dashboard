"""Relay a single local dashboard v2 preview over SSH, with bounded in-flight frames.

Stdout carries the original frame protocol, stdin returns one frame ID after
the Mac flushes each packet. No access to motors, credentials or control bus.
"""
import http.client
import os
import select
import struct
import sys
import time

# Reuse the dashboard's existing encoders. Only the lowest rung needs a
# further decode at half scale. Limit speed there if fast JPEG isn't installed.
try:
    import simplejpeg
except ImportError:
    simplejpeg = None


class Pacer:
    def __init__(self, limit):
        self.limit = limit
        self.level = min(1, limit)
        self.pending = {}
        self.good_since = None
        self.cooldown = 0
        self.next_send = 0
        self.rtt = None
        self.last_change = -1
        self.strikes = 0
        self.probe_delay = 4.

    def slow(self, now):
        self.good_since = None
        if now - self.last_change < .55:
            return
        if self.level:
            if now - self.last_change < 3:
                self.probe_delay = min(45., self.probe_delay * 2)
            self.level -= 1
            self.last_change = now
        self.cooldown = now + self.probe_delay
        self.strikes = 0

    def ack(self, key, now):
        sent = self.pending.pop(key, None)
        if sent is None:
            return
        delay = now - sent
        self.rtt = delay if self.rtt is None else .8*self.rtt + .2*delay
        # A rising delivery time warns of a full path before the viewer's
        # 250 ms age limit. A single moderate jitter spike isn't a trend.
        self.strikes = self.strikes + 1 if delay > .145 else max(0, self.strikes - 1)
        if delay > .24 or self.strikes >= 3 or self.rtt > .175:
            self.slow(now)
        elif self.rtt < .108 and delay < .16:
            if self.good_since is None:
                self.good_since = now
            if self.level < self.limit and now >= self.cooldown and now-self.good_since >= 3:
                self.level += 1
                self.last_change = now
                self.good_since = None
            if now - self.last_change > 20:
                self.probe_delay = 4.
        else:
            self.good_since = None

    def ready(self, key, now):
        if self.pending and now - min(self.pending.values()) > .18:
            self.slow(now)
        # Drop frames here on the Pi. Never queue them in the SSH channel.
        return len(self.pending) < 3 and key not in self.pending and now >= self.next_send


def shrink(payload, people):
    start = 8
    if people:
        start += 2 + struct.unpack_from('!H', payload, start)[0]
    if simplejpeg is None:
        return payload
    pixels = simplejpeg.decode_jpeg(payload[start:], min_width=320, min_height=180,
                                    fastdct=True, fastupsample=True)
    small = simplejpeg.encode_jpeg(pixels, quality=46, colorsubsampling='420', fastdct=True)
    return payload[:start] + small


def run(limit, people):
    pace = Pacer(limit)
    headers = {'X-BotBox-Video': '2', 'X-BotBox-Overlay': 'async'}
    if people:
        headers['X-BotBox-People'] = '1'
    ackbuf = b''
    connection = None
    source = None
    while True:
        while select.select([0], [], [], 0)[0]:
            buf = os.read(0, 1024)
            if not buf:
                return
            ackbuf += buf
            while len(ackbuf) >= 4:
                pace.ack(struct.unpack('!I', ackbuf[:4])[0], time.monotonic())
                ackbuf = ackbuf[4:]
        desired = max(1, pace.level)
        if source != desired:
            if connection:
                response.close()
                connection.close()
            connection = http.client.HTTPConnection('127.0.0.1', 8090, timeout=4)
            path = '/api/camera-stream' + ('?driving=1' if desired == 1 else '')
            connection.request('GET', path, headers={**headers, 'X-BotBox-Limit': str(int(desired == 2))})
            response = connection.getresponse()
            if (response.status != 200 or response.getheader('X-BotBox-Video') != '2'
                    or (response.getheader('X-BotBox-People') == '1') != people):
                raise RuntimeError('Incompatible local video stream')
            source = desired
        head = response.read(8)
        if not head:
            return
        key, size = struct.unpack('!II', head)
        if size > 1_000_000:
            raise ValueError('Oversize frame')
        data = response.read(size) if size else b''
        now = time.monotonic()
        if not size or len(data) != size or not pace.ready(key, now):
            continue
        age = time.time()*1000 - struct.unpack_from('!d', data)[0]
        if age > 200:
            continue
        if pace.level == 0:
            data = shrink(data, people)
            pace.next_send = now + (.059 if simplejpeg is not None else .12)
        pace.pending[key] = now
        sys.stdout.buffer.write(struct.pack('!II', key, len(data)) + data)
        sys.stdout.buffer.flush()


if __name__ == '__main__':
    os.nice(5)
    run(int(sys.argv[1]), sys.argv[2] == '1')
