"""Latest waypoint sensor snapshot, never a command or a drive lease.

The supervisor is the only writer. A route inherits a read-only descriptor
for anonymous RAM. Any change to a decision input invalidates the slot under
the sensor lock. An unavailable or racing slot costs one ordinary socket read.
"""
import mmap
import os
import struct
import threading
import time
import zlib

from control_bus import profile
from onboard import snapshot_reply

HEADER = struct.Struct('<IIIQQ')
LIMIT = 2_000_000
LIFETIME_US = 25_000
# A zero sequence always forbids use. The rest of an invalid header may
# name the last change so the route trace can separate misses by source.
INVALID = bytes(4)
REASONS = {key: key.encode('ascii').ljust(HEADER.size-4, b'\0')
           for key in ('drive_status','map_pose','map','trajectory','ros','lidar',
                       'ultrasonic','ultrasonic_stop','floor','reset','writer_error','changed')}


class DecisionSlot:
    def __init__(self):
        fd = os.memfd_create('botbox-decision', os.MFD_CLOEXEC)
        try:
            os.ftruncate(fd, HEADER.size + LIMIT)
            self.buffer = mmap.mmap(fd, 0)
            self.reader = os.open(f'/proc/self/fd/{fd}', os.O_RDONLY | os.O_CLOEXEC)
        finally:
            os.close(fd)
        self.version = 0
        self.wake = threading.Event()

    def close(self):
        self.buffer.close()
        os.close(self.reader)

    def invalidate(self, source='changed', *, refresh=False):
        # Never assemble a snapshot on the sensor or command thread.
        self.buffer[:4] = INVALID
        self.version += 1
        if source.startswith('ultrasonic_') and source != 'ultrasonic_stop':
            source = 'ultrasonic'
        self.buffer[4:HEADER.size] = REASONS.get(source, REASONS['changed'])
        if refresh and not self.wake.is_set():
            self.wake.set()

    def prepare(self, d):
        # Coalesce a burst under the same lock as invalidation. Changes
        # during encoding set the event again and supersede this build.
        with d.lock:
            self.wake.clear()
            if d.map_reset['pending']:
                self.invalidate('reset')
                return False
            if self.buffer[:4] != INVALID:
                self.invalidate()
            version = self.version
        started = time.monotonic_ns() // 1000
        profile.expires_us = started + LIFETIME_US
        try:
            _, body = snapshot_reply(d, None)
            expires = profile.expires_us
        finally:
            profile.expires_us = None
        if not body or len(body) > LIMIT or expires <= started:
            return False
        self.buffer[HEADER.size:HEADER.size+len(body)] = body
        header = HEADER.pack(1 + version % 0xffffffff, len(body), zlib.crc32(body), started, expires)
        with d.lock:
            if self.version != version or d.map_reset['pending'] or time.monotonic_ns() // 1000 >= expires:
                return False
            # Publish the sequence last. The reader checks both copies and CRC.
            self.buffer[4:HEADER.size] = header[4:]
            self.buffer[:4] = header[:4]
            return True

    def run(self, d):
        while not d.stop_event.is_set():
            if not self.wake.wait(.25):
                continue
            if d.stop_event.is_set():
                break
            if d.routes.proc is None or d.routes.cancelled or d.routes.state.get('voiceMove'):
                self.wake.clear()
                continue
            try:
                self.prepare(d)
            except (OSError, ValueError, TypeError, KeyError, OverflowError):
                with d.lock:
                    self.invalidate('writer_error')
