"""BotBox sprayer_can_node.ino v1. No bus access or background work on import.

Use a dedicated SocketCAN worker at 500 kbit/s, separate from motor I/O.
Only the worker may advance the sequence or call tick. A UI hold must be
renewed explicitly. Status is the Arduino's applied state, not a flow sensor.
"""
from dataclasses import dataclass
import math
import struct


COMMAND_ID, STATUS_ID = 0x120, 0x121
FRAME = struct.Struct("=IB3x8s")  # Linux classic CAN, native byte order
PERIOD = .100
WATCHDOG = .500  # v1 checks elapsed millis() > CMD_TIMEOUT_MS
MAX_AGE = WATCHDOG / 2
FAULT_TIMEOUT, FAULT_BAD_FRAME, FAULT_CAN = 1, 2, 4


def command(first, second, sequence):
    for value, limit in ((first, 100), (second, 100), (sequence, 255)):
        if type(value) is not int or not 0 <= value <= limit:
            raise ValueError("Invalid sprayer command")
    flags = int(first > 0) | (int(second > 0) << 1)
    return FRAME.pack(COMMAND_ID, 4, bytes((flags, first, second, sequence)))


@dataclass(frozen=True)
class Status:
    flags: int
    first: int
    second: int
    sequence: int
    faults: int
    errors: int
    count: int
    version: int

    @property
    def applied(self):
        return self.first if self.flags & 1 else 0, self.second if self.flags & 2 else 0


def decode(frame):
    """Ignore unrelated traffic. Reject malformed, RTR, error and extended frames."""
    identifier, length, data = FRAME.unpack(frame)
    if identifier != STATUS_ID:
        return None
    status = Status(*data)
    if (length != 8 or status.version != 1 or status.flags & ~3
            or max(status.first, status.second) > 100
            or status.flags & 1 and not status.first
            or status.flags & 2 and not status.second):
        raise ValueError("Invalid sprayer status")
    return status


class Sprayer:
    """Single-owner state machine. Returns frames for a transport to send.

    No transmissions until a compatible board advertises itself. Each
    connection requires an acknowledged OFF command before a new hold.
    Stop, fault, stale control or feedback cancels the hold permanently.
    """
    def __init__(self):
        self.status = None
        self.received = self.sent = self.hold_at = -math.inf
        self.wanted = (0, 0)
        self.pending = None
        self.ready = False
        self.sequence = 0
        self.off_due = False
        self.shutdown_at = None
        self.applied = (0, 0)

    def stop(self, *, reported_on=False):
        self.off_due |= reported_on or any(self.applied) or bool(self.pending and any(self.pending[0]))
        self.wanted = (0, 0)
        self.applied = (0, 0)
        self.ready = False
        self.pending = None
        self.hold_at = -math.inf
        if self.shutdown_at is None:
            self.sent = -math.inf

    def _disconnect(self):
        # A new connection must start passive, even after a lost OFF reply.
        self.stop()
        self.shutdown_at = None
        self.off_due = False
        self.status = None
        self.received = self.sent = -math.inf

    def receive(self, frame, now):
        try:
            state = decode(frame)
        except (ValueError, struct.error):
            self.stop()
            raise
        if state is None:
            return
        if not math.isfinite(now):
            self.stop()
            raise ValueError("Invalid feedback timestamp")
        if not 0 <= now - self.received < MAX_AGE:
            self._disconnect()
            self.sequence = state.sequence
        previous = self.status
        self.status, self.received = state, now
        if self.shutdown_at is not None:
            # A periodic v1 status also confirms the outputs are off, even
            # if the immediate reply was lost or the watchdog fired.
            if not state.flags and (state.sequence == self.sequence or
                                    state.faults & FAULT_TIMEOUT):
                self.shutdown_at = None
                self.sent = -math.inf
                self.sequence = state.sequence
            return
        if self.pending and previous == state:
            # v1 publishes periodically as well as on command. An old
            # heartbeat (including idle timeout) is never a new ACK.
            return
        if state.faults or state.errors:
            self.stop()
        elif self.pending:
            speeds, count = self.pending
            if (state.sequence == self.sequence and state.count == count and
                    state.applied == speeds == (state.first, state.second) and
                    0 <= now - self.sent < MAX_AGE):
                self.ready = True
                self.applied = speeds
                self.pending = None
            else:
                self.stop()
        elif self.ready and (state.applied != self.applied or
                             state.sequence != self.sequence or
                             state.count != previous.count):
            self.stop()

    def hold(self, first, second, now):
        if not self.ready or not 0 <= now - self.received < MAX_AGE:
            self.stop()
            raise RuntimeError("Waiting for healthy sprayer feedback")
        try:
            command(first, second, 0)
        except ValueError:
            self.stop()
            raise
        if not first and not second:
            self.stop()
            return
        self.wanted, self.hold_at = (first, second), now

    def tick(self, now, *, enabled=False):
        """Poll with monotonic seconds. Return None or one standard CAN frame."""
        if self.status is None:
            return None
        if not math.isfinite(now) or not 0 <= now - self.received < MAX_AGE:
            self.stop()
            final = command(0, 0, (self.sequence+1) % 256) if self.off_due else None
            self._disconnect()
            return final
        if self.shutdown_at is not None:
            # Never renew ON here. Retry OFF only on fresh evidence that
            # the last OFF failed, and only within one firmware watchdog.
            if now - self.shutdown_at >= WATCHDOG:
                self.shutdown_at = None
                return None
            if (not self.status.flags or self.received <= self.sent or
                    now - self.sent < PERIOD - 1e-9):
                return None
            self.off_due = True
        if ((enabled is not True and (self.ready or any(self.wanted))) or
                (any(self.wanted) and not 0 <= now - self.hold_at < MAX_AGE)):
            self.stop()
        if enabled is not True and not self.off_due:
            return None
        if now - self.sent < PERIOD - 1e-9:
            return None
        if self.pending is not None:
            # No verified acknowledgement by the next command deadline.
            self.stop()
        self.sequence = (self.sequence + 1) % 256
        self.sent = now
        self.off_due = False
        if enabled is not True:
            if self.shutdown_at is None:
                self.shutdown_at = now
            return command(0, 0, self.sequence)
        self.pending = self.wanted, (self.status.count + 1) % 256
        return command(*self.wanted, self.sequence)
