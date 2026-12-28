"""Read-only Qorvo FiRa telemetry. Never send commands to a USB board."""
from collections import deque
from itertools import islice
import re
import os
import select
import secrets
import threading
import time

ANCHORS = {1: "000760228868", 2: "000760228787"}
HISTORY_MS = 330_000  # five minutes plus space to warm up a trailing average
ROWS_PER_SECOND = 40 * len(ANCHORS)
# Allow one extra second for serial bursts and both ends of the history window.
HISTORY_CAP = (HISTORY_MS // 1000 + 1) * ROWS_PER_SECOND
FOLLOW_WINDOW_MS = 1200  # one-second fit plus a margin for late packets
FOLLOW_CAP = ROWS_PER_SECOND * FOLLOW_WINDOW_MS // 1000
HEADER = b"SESSION_INFO_NTF:"
PEER = re.compile(rb'\[\s*mac_address\s*=\s*0x0+\s*,\s*status\s*=\s*"([A-Z0-9_]+)"((?:[^\[\]]|\[cm\])*)\]')
BLOCK = re.compile(rb'\bblock_index\s*=\s*(\d{1,10})\b')
SEQ = re.compile(rb'\bsequence_number\s*=\s*(\d{1,10})\b')
DISTANCE = re.compile(rb'\bdistance\[cm\]\s*=\s*(-?\d{1,10})\b')


def now_ms():
    return time.monotonic_ns() // 1_000_000


class Frames:
    """A USB read can split any field, contain multiple rounds or start mid-frame."""
    def __init__(self):
        self.buf = b''

    def feed(self, chunk):
        self.buf += chunk
        while True:
            start = self.buf.find(HEADER)
            if start < 0:
                self.buf = self.buf[-(len(HEADER)-1):]
                return
            self.buf = self.buf[start:]
            end = self.buf.find(b'}')
            newer = self.buf.find(HEADER, len(HEADER))
            if newer >= 0 and (end < 0 or newer < end):
                self.buf = self.buf[newer:]
                continue
            if end < 0:
                if len(self.buf) > 4096:
                    self.buf = self.buf[-(len(HEADER)-1):]
                return
            packet, self.buf = self.buf[:end], self.buf[end+1:]
            peer, block, seq = PEER.search(packet), BLOCK.search(packet), SEQ.search(packet)
            if not (peer and block and seq):
                continue
            status = peer[1].decode('ascii')
            value = None
            if status == 'SUCCESS':
                m = DISTANCE.search(peer[2])
                if m and 0 <= int(m[1]) < 65535:
                    value = int(m[1])
                else:
                    status = 'INVALID'
            yield int(seq[1]), int(block[1]), value, status


def read_frames(port, stop):
    """Drain one bounded chunk per USB burst, independent of frame boundaries."""
    frames = Frames()
    while not stop.is_set():
        if not select.select([port], [], [], .25)[0]:
            continue
        # These USB serial links can wake the Pi for every single byte.
        # Coalesce for 1 ms after readiness, never wait for a whole packet.
        if stop.wait(.001):
            break
        try:
            data = os.read(port.fileno(), 4096)
        except BlockingIOError:
            continue
        if not data:
            raise OSError('UWB port disconnected')
        yield from frames.feed(data)


class Ranges:
    def __init__(self):
        self.lock = threading.Lock()
        self.epoch = secrets.token_hex(8)
        self.events = deque(maxlen=HISTORY_CAP)
        self.cursor = 0
        self.connected = set()
        self.link_generation = 0
        self.link_since = {}
        self.latest = {}
        self.recent = {i: deque(maxlen=10) for i in ANCHORS}

    def link(self, anchor, up):
        with self.lock:
            self.link_generation += 1
            self.link_since[anchor] = now_ms()
            if up:
                self.connected.add(anchor)
            else:
                self.connected.discard(anchor)
            self.latest.pop(anchor, None)
            self.recent[anchor].clear()

    def record(self, anchor, frame):
        seq, block, cm, status = frame
        with self.lock:
            ts = now_ms()
            recent = self.recent[anchor]
            if any(seq == s and block == b and ts-t < 900 for s, b, t in recent):
                return
            recent.append((seq, block, ts))
            self.cursor += 1
            # Numeric payloads keep history small. 0 cm is a real reading.
            row = (ts, anchor, block, cm, None if status == 'SUCCESS' else status)
            self.latest[anchor] = row
            self.events.append(row)
            while self.events and ts - self.events[0][0] > HISTORY_MS:
                self.events.popleft()

    def latest_for_follow(self):
        """Copy just the working window for the control loop."""
        with self.lock:
            rows = []
            if self.events:
                cutoff = self.events[-1][0] - FOLLOW_WINDOW_MS
                for row in islice(reversed(self.events), FOLLOW_CAP):
                    if row[0] <= cutoff:
                        break
                    rows.append(row)
                rows.reverse()
            return dict(epoch=self.epoch, now=now_ms(), link_generation=self.link_generation,
                        link_since=dict(self.link_since), online=sorted(self.connected),
                        rows=rows)

    def snapshot(self, epoch='', after=0):
        with self.lock:
            now = now_ms()
            reset = epoch != self.epoch or not self.cursor-len(self.events) <= after <= self.cursor
            if reset:
                rows = list(self.events)
            else:
                count = self.cursor-after
                rows = list(islice(reversed(self.events), count))
                rows.reverse()
            return dict(epoch=self.epoch, now=now, cursor=self.cursor, reset=reset,
                        link_generation=self.link_generation, link_since=dict(self.link_since),
                        online=sorted(self.connected), latest=dict(self.latest),
                        rows=[r for r in rows if now-r[0] <= HISTORY_MS])

    def run(self, anchor, stop):
        try:
            import serial
        except ImportError:
            print('UWB unavailable. Install python3-serial.')
            return
        path = '/dev/serial/by-id/usb-SEGGER_J-Link_' + ANCHORS[anchor] + '-if00'
        while not stop.is_set():
            try:
                with serial.Serial(path, 115200, timeout=.25, exclusive=True) as port:
                    port.reset_input_buffer()
                    self.link(anchor, True)
                    for frame in read_frames(port, stop):
                        self.record(anchor, frame)
            except (OSError, serial.SerialException):
                pass  # A missing or replugged board must not affect other sensors.
            finally:
                self.link(anchor, False)
            stop.wait(1.0)
