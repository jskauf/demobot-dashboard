"""Parked manual sprayer. No SocketCAN activity until run() is started."""
import hmac
import math
import secrets
import select
import socket
import struct
import threading
import time

from sprayer_can import (COMMAND_ID, STATUS_ID, FRAME, MAX_AGE, PERIOD,
                         FAULT_TIMEOUT, FAULT_BAD_FRAME, FAULT_CAN, Sprayer, decode)

IDLE = 30.0
ACK_LIMIT = PERIOD


def drive_block(drive, now_ms):
    """Use cached motor health. Disarmed wheel samples arrive at 2 Hz."""
    if not drive or drive.get('online') is not True:
        return 'Drive offline'
    if drive.get('estop') is not False:
        return 'Check E-stop'
    if drive.get('fault') != 0:
        return 'Drive fault'
    stamp = drive.get('rpm_stamp_ms')
    if not isinstance(stamp, (int, float)) or not 0 <= now_ms - stamp <= 750:
        return 'Waiting for wheel feedback'
    if (drive.get('armed') is not False or drive.get('rpm') != [0, 0]
            or drive.get('odom_rpm', drive.get('rpm')) != [0, 0]
            or drive.get('driver') or drive.get('follow_active')):
        return 'Park and disarm the drive'
    return ''


def open_can(channel):
    # Exact standard data IDs. Never drain the motor driver's receive queue.
    bus = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
    try:
        mask = 0xE00007FF  # include EFF, RTR and error bits
        bus.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FILTER,
                       struct.pack('=IIII', STATUS_ID, mask, COMMAND_ID, mask))
        bus.setblocking(False)
        bus.bind((channel,))
        return bus
    except Exception:
        bus.close()
        raise


class SprayerService:
    def __init__(self, interlock, *, clock=time.monotonic):
        self.lock = threading.Lock()
        self.interlock = interlock
        self.clock = clock
        self.pin = ''
        self.node = Sprayer()
        self.owner = None
        self.seq = 0
        self.until = self.conflict = self.last_hold = -math.inf
        self.error = ''
        self.confirmed = False

    def _cancel(self):
        # While we own the board, believe a fresh ON report even if it
        # disagrees with our last ACK. A passive listener never takes over.
        state = self.node.status
        self.node.stop(reported_on=bool(self.owner and state and state.flags))
        self.owner = None
        self.confirmed = False
        self.until = -math.inf

    def stop(self):
        with self.lock:
            self._cancel()

    def _reason(self, now):
        state = self.node.status
        if now < self.conflict:
            return 'Another sprayer controller detected'
        if self.error or state is None or not 0 <= now - self.node.received < MAX_AGE:
            return self.error or 'Waiting for sprayer'
        if state.errors or state.faults & FAULT_CAN:
            return 'CAN fault'
        if state.faults & FAULT_BAD_FRAME:
            return 'Bad CAN frame · check controller and reset board'
        if state.faults & ~(FAULT_TIMEOUT | FAULT_BAD_FRAME | FAULT_CAN):
            return 'Unknown board fault'
        if state.faults & FAULT_TIMEOUT and (state.flags or self.confirmed):
            return 'Board timeout'
        if not self.owner and (self.node.off_due or self.node.shutdown_at is not None):
            return 'Waiting for outputs off'
        if not self.owner and state.flags:
            return 'Unexpected active pump'
        return self.interlock()

    def _check(self, now, *, receiving=False):
        if not self.owner:
            return
        node = self.node
        if (self._reason(now) or now >= self.until or
                (any(node.wanted) and now - self.last_hold >= MAX_AGE) or
                (node.pending and (now - node.sent > ACK_LIMIT + 1e-9 or
                                   (not receiving and now - node.sent >= ACK_LIMIT))) or
                (self.confirmed and not node.ready)):
            self._cancel()

    def status(self):
        with self.lock:
            now = self.clock()
            self._check(now)
            node = self.node
            state = node.status if not self.error and 0 <= now - node.received < MAX_AGE else None
            reason = self._reason(now)
            return dict(online=bool(state), enabled=bool(self.owner),
                        ready=bool(self.owner and node.ready and not reason),
                        pin=bool(self.pin), reason=reason, clockMs=int(now*1000),
                        applied=list(state.applied) if state else None,
                        sequence=state.sequence if state else None,
                        commands=state.count if state else None,
                        feedbackAgeMs=int((now-node.received)*1000) if state else None,
                        faults=state.faults if state else None,
                        errors=state.errors if state else None,
                        version=state.version if state else None)

    def request(self, data):
        if not isinstance(data, dict):
            return 400, {'error': 'Expected a sprayer command'}
        with self.lock:
            now = self.clock()
            action = data.get('action')
            if action == 'stop':
                self._cancel()
                return 200, {'stopRequested': True}
            self._check(now)
            if action == 'enable':
                supplied = data.get('pin', '')
                if self.pin and (not isinstance(supplied, str) or
                                 not hmac.compare_digest(supplied.encode(), self.pin.encode())):
                    return 403, {'error': 'Incorrect drive PIN'}
                reason = self._reason(now)
                if reason or self.owner:
                    return 409, {'error': reason or 'Sprayer in use'}
                self.node.stop()
                self.confirmed = False
                self.owner = secrets.token_hex(16)
                self.seq = 0
                self.until = now + IDLE
                return 200, {'session': self.owner}
            if action != 'hold':
                return 400, {'error': 'Unknown sprayer command'}
            if not self.owner or data.get('session') != self.owner:
                return 409, {'error': 'Enable the sprayer again'}
            seq, stamp = data.get('seq'), data.get('timeMs')
            if type(seq) is not int or seq <= self.seq:
                return 409, {'error': 'Old sprayer command'}
            self.seq = seq
            speeds = data.get('speeds')
            if (not isinstance(speeds, list) or len(speeds) != 2 or
                    any(type(p) is not int or not 0 <= p <= 100 for p in speeds)):
                self._cancel()
                return 400, {'error': 'Expected two pump speeds from 0 to 100'}
            if not any(speeds):
                self.node.stop()
                self.confirmed = False
            else:
                if (type(stamp) is not int or not 0 <= now*1000-stamp < MAX_AGE*1000
                        or not self.node.ready):
                    self._cancel()
                    return 409, {'error': 'Sprayer control expired'}
                self.last_hold = stamp/1000
                self.node.hold(*speeds, now)
            self.until = now + IDLE
            return 200, {'seq': seq}

    def receive(self, packet):
        with self.lock:
            now = self.clock()
            try:
                # SocketCAN excludes our own transmissions by default.
                if FRAME.unpack(packet)[0] == COMMAND_ID:
                    self._cancel()
                    self.conflict = now + 1.
                    return
                if decode(packet) is None:
                    return
                self._check(now, receiving=True)
                awaiting = self.node.pending is not None
                self.node.receive(packet, now)
                self.error = ''
                if self.owner and awaiting and not self.node.pending and not self.node.ready:
                    self._cancel()
                if self.owner and self.node.ready:
                    self.confirmed = True
                self._check(now)
            except (ValueError, struct.error):
                self._cancel()
                # Retain the last valid frame internally so tick can issue OFF.
                self.error = 'Invalid sprayer status'

    def transmit(self, bus, *, shutdown=False):
        # Nonblocking send under the same lock as Stop. No queued ON frames.
        with self.lock:
            now = self.clock()
            if shutdown:
                self._cancel()
            self._check(now)
            packet = self.node.tick(now, enabled=bool(self.owner))
            if packet is not None and bus.send(packet) != FRAME.size:
                raise OSError('Short CAN write')

    def run(self, stop_event, channel='can0', opener=open_can):
        while not stop_event.is_set():
            try:
                with opener(channel) as bus:
                    try:
                        while not stop_event.is_set():
                            if select.select([bus], [], [], .01 if self.owner else .05)[0]:
                                for _ in range(16):
                                    try:
                                        packet = bus.recv(FRAME.size)
                                    except BlockingIOError:
                                        break
                                    self.receive(packet)
                            self.transmit(bus, shutdown=stop_event.is_set())
                    finally:
                        self.transmit(bus, shutdown=True)
            except (OSError, AttributeError, ValueError):
                with self.lock:
                    self._cancel()
                    self.node = Sprayer()
                    self.error = 'CAN offline'
                stop_event.wait(1.)
