"""Latest waypoint sensor snapshot, never a command or a drive lease.

The supervisor is the only writer. A route inherits a read-only descriptor
for anonymous RAM. Drive feedback and other inputs have independent sequences.
Updates invalidate their block under the sensor lock. An unavailable or racing slot costs one ordinary socket read.
"""
import json
import mmap
import os
import struct
import threading
import time
import zlib

from sonar_schedule import MAX_AGE as SONAR_MAX_AGE
from control_bus import profile
from onboard import snapshot_reply
from compute_pool import shorten_control_slice

HEADER = struct.Struct('<IIIQQ')
LIMIT = 2_000_000
LIFETIME_US = 25_000
# Refresh from source samples near the end of a quiet interval. Original
# sample deadlines always win, and a delayed builder must never busy-loop.
RENEW_LEAD_US = LIFETIME_US // 3
DRIVE_OFFSET = HEADER.size + LIMIT
DRIVE_LIMIT = 16_384
DRIVE_MAX_AGE = 1.1
SONAR_OFFSET = DRIVE_OFFSET + HEADER.size + DRIVE_LIMIT
SONAR_LIMIT = 4096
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
            os.ftruncate(fd, SONAR_OFFSET + HEADER.size + SONAR_LIMIT)
            self.buffer = mmap.mmap(fd, 0)
            self.reader = os.open(f'/proc/self/fd/{fd}', os.O_RDONLY | os.O_CLOEXEC)
        finally:
            os.close(fd)
        self.version = self.drive_version = self.sonar_version = 0
        self.split_sonar = False
        self.sonar_patches = 0
        self.split_drive = False
        self.builds = self.published = self.superseded = self.drive_patches = 0
        self.errors = self.invalidated_us = self.delay_us = self.build_us = 0
        self.valid_until = self.renew_at = self.renewals = 0
        self.building = False
        self.writer = threading.Lock()
        self.fragments = None
        self.pose_writes = self.reused_scans = 0
        self.wake = threading.Event()

    def close(self):
        self.buffer.close()
        os.close(self.reader)

    def metrics(self):
        return dict(slotBuilds=self.builds, slotPublished=self.published, slotRenewals=self.renewals,
                    slotPoseWrites=self.pose_writes, slotScanReuses=self.reused_scans,
                    slotSuperseded=self.superseded, slotDriveWrites=self.drive_patches,
                    slotSonarWrites=self.sonar_patches,
                    slotErrors=self.errors, slotDelayUs=self.delay_us, slotBuildUs=self.build_us)

    def publish_drive(self, value, ticket, stamp):
        """Called under the sample lock. A failed write disables the fast path."""
        p = DRIVE_OFFSET
        self.buffer[p:p+4] = INVALID
        self.drive_version += 1
        try:
            if not isinstance(value, dict) or not value:
                raise ValueError('missing feedback')
            body = json.dumps(dict(ticket=ticket, drive=value), separators=(',',':'),
                              allow_nan=False).encode()
            if len(body) > DRIVE_LIMIT:
                raise ValueError('oversized feedback')
            start = int(stamp * 1e6)
            header = HEADER.pack(1 + self.drive_version % 0xffffffff, len(body),
                                 zlib.crc32(body), start, start + int(DRIVE_MAX_AGE * 1e6))
        except (ValueError, TypeError, OverflowError, struct.error):
            self.errors += 1
            self.invalidate('drive_status', refresh=True)
            return
        # Never let an older inline sample survive the switch to split mode.
        if not self.split_drive:
            self.invalidate('drive_status', refresh=True)
            self.split_drive = True
        elif start >= self.valid_until and not self.building and not self.wake.is_set():
            # An expired base still needs a fresh capture. Never extend its life.
            self.wake.set()
        self.buffer[p+HEADER.size:p+HEADER.size+len(body)] = body
        self.buffer[p+4:p+HEADER.size] = header[4:]
        self.buffer[p:p+4] = header[:4]
        self.drive_patches += 1

    def publish_sonar(self, samples, channels, key, update, ticket):
        """Publish a whole bank under the sample lock, before replacing the input.
        The oldest individual reading bounds the lifetime of the whole bank.
        Missing or expired data goes through ordinary telemetry instead.
        """
        p = SONAR_OFFSET
        self.buffer[p:p+4] = INVALID
        self.sonar_version += 1
        start = int(update[1] * 1e6)
        bank = {}
        until = start + int(SONAR_MAX_AGE * 1e6)
        try:
            for ch in channels:
                name = f'ultrasonic_{ch}'
                sid, stamp, reading = update if key == name else samples.get(name, (0, 0, None))
                until = min(until, int((stamp + SONAR_MAX_AGE) * 1e6))
                if not sid or not isinstance(reading, dict) or not reading or until <= start:
                    self.invalidate('ultrasonic', refresh=True)
                    return
                bank[str(ch)] = dict(reading, id=sid)
            body = json.dumps(dict(ticket=ticket, ultrasonic=bank), separators=(',',':'),
                              allow_nan=False).encode()
            if len(body) > SONAR_LIMIT:
                raise ValueError('oversized sonar bank')
            header = HEADER.pack(1 + self.sonar_version % 0xffffffff, len(body),
                                 zlib.crc32(body), start, until)
        except (ValueError, TypeError, OverflowError, struct.error):
            self.errors += 1
            self.invalidate('ultrasonic', refresh=True)
            return
        if not self.split_sonar:
            self.invalidate('ultrasonic', refresh=True)
            self.split_sonar = True
        self.buffer[p+HEADER.size:p+HEADER.size+len(body)] = body
        self.buffer[p+4:p+HEADER.size] = header[4:]
        self.buffer[p:p+4] = header[:4]
        self.sonar_patches += 1

    def invalidate(self, source='changed', *, refresh=False, inline=False):
        # Invalidate under the sample lock. Rebuild only after releasing it.
        self.buffer[:4] = INVALID
        self.version += 1
        self.valid_until = self.renew_at = 0
        if source in ('drive_status', 'reset', 'writer_error'):
            self.buffer[DRIVE_OFFSET:DRIVE_OFFSET+4] = INVALID
            self.split_drive = False
        if source.startswith('ultrasonic') or source in ('reset', 'writer_error'):
            self.buffer[SONAR_OFFSET:SONAR_OFFSET+4] = INVALID
            self.split_sonar = False
        if refresh and not self.invalidated_us:
            self.invalidated_us = time.monotonic_ns() // 1000
        elif not refresh:
            self.invalidated_us = 0
        if source.startswith('ultrasonic_') and source != 'ultrasonic_stop':
            source = 'ultrasonic'
        self.buffer[4:HEADER.size] = REASONS.get(source, REASONS['changed'])
        if refresh and not inline and not self.wake.is_set():
            self.wake.set()

    def encode(self, packet, prepared):
        """Encode motion separately. Only immutable, identical sensor data can repeat.

        Recompute time, anchor, pose, grid proof, drive and sonar on every capture.
        All fragments are published in one generation with one CRC.
        """
        scan, mapping = packet['lidar'], packet['mapping']
        points, floor = scan['points'], mapping['floor']
        def encode(value):
            return json.dumps(value, separators=(',', ':'), allow_nan=False).encode()
        # A scan ID names one immutable sweep within a reset epoch. An anchor
        # can appear, move or disappear as wheel history changes.
        epoch = (mapping['reset']['ticket'], scan['id'])
        cached = self.fragments
        if cached and cached[0] == epoch and points is cached[1]:
            static = cached[2]
            self.reused_scans += 1
        else:
            fields = {k:v for k,v in scan.items() if k not in ('points','scan_odom','scan_ticket')}
            rays = prepared[1] if prepared and points is prepared[0] else encode(points)
            static = encode(fields)[:-1] + b',"points":' + rays
        grid = cached[4] if cached and floor is cached[3] else encode(floor)
        self.fragments = epoch, points, static, floor, grid
        other = {k:v for k,v in packet.items() if k not in ('lidar','mapping')}
        motion = {k:v for k,v in mapping.items() if k != 'floor'}
        anchor = {k:scan[k] for k in ('scan_odom','scan_ticket') if k in scan}
        suffix = b',' + encode(anchor)[1:] if anchor else b'}'
        return (encode(other)[:-1] + b',"mapping":' + encode(motion)[:-1] +
                b',"floor":' + grid + b'},"lidar":' + static + suffix + b'}')

    def capture(self, pending=False):
        # Inside telemetry's sample lock, before it copies any references.
        # The same read covers all invalidations up to this exact point.
        if self.wake.is_set():
            self.wake.clear()
        if pending:
            self.invalidate('reset')
            # Reset completion can clear pending without another generation
            # bump. This capture must remain unusable even in that case.
            profile.captured_version = None
            return False
        profile.captured_version = self.version
        return self.split_drive

    def prepare(self, d):
        with self.writer:
            try:
                return self._prepare(d)
            finally:
                self.building = False

    def publish_pose(self, d):
        """The pose producer has just released the sample lock. Never queue
        behind a renewal or let two writers publish the same generation."""
        if not self.writer.acquire(False):
            self.wake.set()
            return
        try:
            if self._prepare(d):
                self.pose_writes += 1
            else:
                self.wake.set()
        except (OSError, ValueError, TypeError, KeyError, OverflowError, struct.error):
            with d.lock:
                self.errors += 1
                self.invalidate('writer_error', refresh=True)
        finally:
            self.building = False
            self.writer.release()

    def _prepare(self, d):
        # The live telemetry capture takes the generation fence under the
        # same lock as the sample references. Keep legacy producers fenced too.
        self.building = True
        self.builds += 1
        self.renew_at = 0
        profile.captured_version = None
        if not hasattr(d, 'prepared_points'):
            with d.lock:
                self.capture(d.map_reset['pending'])
        profile.builder = self
        started = time.monotonic_ns() // 1000
        profile.expires_us = started + LIFETIME_US
        try:
            _, body = snapshot_reply(d, None)
            expires = profile.expires_us
            version = profile.captured_version
        finally:
            profile.builder = None
            profile.expires_us = None
        if version is None or not body or len(body) > LIMIT or expires <= started:
            return False
        # Every publication, including an unchanged generation, needs a
        # distinct sequence. Leave the old block readable while encoding.
        header = HEADER.pack(1 + self.published % 0xffffffff, len(body), zlib.crc32(body), started, expires)
        payload = header[4:] + body
        with d.lock:
            now = time.monotonic_ns() // 1000
            if self.version != version or d.map_reset['pending'] or now >= expires:
                self.superseded += 1
                return False
            # Publish the sequence last. The reader checks both copies and CRC.
            self.buffer[:4] = INVALID
            self.buffer[4:4+len(payload)] = payload
            self.buffer[:4] = header[:4]
            self.valid_until = expires
            # An earlier individual expiry cannot be postponed by re-encoding.
            # New publications wake us immediately even when no timer is due.
            if expires == started + LIFETIME_US and now < expires - RENEW_LEAD_US:
                self.renew_at = expires - RENEW_LEAD_US
            self.published += 1
            self.build_us = now - started
            self.delay_us = now - (self.invalidated_us or started)
            self.invalidated_us = 0
            return True

    def run(self, d):
        shorten_control_slice()
        while not d.stop_event.is_set():
            due = self.renew_at
            delay = max(0., (due - time.monotonic_ns()//1000)/1e6) if due else .25
            signalled = self.wake.wait(delay)
            if not signalled and (not due or due != self.renew_at):
                continue
            if d.stop_event.is_set():
                break
            if d.routes.proc is None or d.routes.cancelled or d.routes.state.get('voiceMove'):
                self.renew_at = 0
                self.wake.clear()
                continue
            if not signalled:
                self.renewals += 1
            try:
                self.prepare(d)
            except (OSError, ValueError, TypeError, KeyError, OverflowError):
                with d.lock:
                    self.errors += 1
                    self.invalidate('writer_error')
