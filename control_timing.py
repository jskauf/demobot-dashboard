"""Scheduling and ordering primitives for the Pi's local status stream."""
import math


def next_slot(scheduled, period, now):
    """Keep absolute phase. Never issue a burst to make up for missed ticks."""
    return scheduled + period * max(1, math.floor((now - scheduled) / period) + 1)


class DriveSnapshots:
    """Single ordered status cache shared by polling and command replies.

    Caller holds the sample lock while accepting a reply and publishing it.
    Source timestamps never change on a repeated RPM sample. A late poll may
    not undo a newer Stop, a wheel update or a service restart.
    """
    def __init__(self):
        self.generation = None
        self.seq = -1
        self.accepted_at = -1.
        self.wheel = None

    def accept(self, status, issued, received, wall_ms):
        gen = status.get('drive_generation')
        seq = status.get('drive_seq')
        if gen is None and seq is None and self.generation is None:
            # Compatible with the original service during a staged update.
            if issued < self.accepted_at:
                return None
        elif not (isinstance(gen, str) and gen and type(seq) is int and seq >= 0):
            return None
        elif gen != self.generation:
            if issued < self.accepted_at:
                return None
            self.generation, self.wheel = gen, None
        elif seq <= self.seq:
            return None
        self.seq = seq
        self.accepted_at = received
        result = {k:v for k,v in status.items() if k != 'mine'}
        result['status_received_ms'] = wall_ms
        # A bad RPM record cannot hide an E-stop or a loss of ownership.
        sample = status.get('rpm_sample_id')
        stamp = status.get('rpm_stamp_ms')
        mono = status.get('rpm_mono_ms')
        speeds = status.get('rpm')
        valid = (type(sample) is int and sample >= 0 and type(stamp) is int and
                 0 < stamp <= wall_ms+50 and isinstance(speeds,list) and len(speeds)==2
                 and all(type(v) in (int,float) and math.isfinite(v) for v in speeds)
                 and (gen is None or (type(mono) in (float,int) and 0 <= mono <= received*1000+1)))
        if valid:
            candidate = (sample,stamp,mono,tuple(speeds))
            prev = self.wheel
            if prev is not None:
                valid = candidate == prev or (sample > prev[0] and
                    (mono > prev[2] if gen is not None else stamp >= prev[1]))
        if valid:
            self.wheel = candidate
            result['rpm'] = list(speeds)
        else:
            result.update(rpm=[],rpm_stamp_ms=None,rpm_sample_id=None,rpm_mono_ms=None)
        return result
