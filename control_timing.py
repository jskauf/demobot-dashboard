"""Scheduling and ordering primitives for the Pi's local status stream."""
import math
import threading
import time

POSE_PERIOD = 1 / 40


def next_slot(scheduled, period, now):
    """Keep absolute phase. Never issue a burst to make up for missed ticks."""
    return scheduled + period * max(1, math.floor((now - scheduled) / period) + 1)


class MotionReader:
    """One local read in flight, one completed sample, no queue of old reads."""
    def __init__(self, fetch, first_due, period=POSE_PERIOD):
        self.fetch = fetch
        self.period = period
        self.stopping = threading.Event()
        self.lock = threading.Lock()
        self.latest = None
        self.worker = threading.Thread(target=self._run, args=(first_due,), name='odom-input')
        self.worker.start()

    def _run(self, due):
        while not self.stopping.wait(max(0., due - time.monotonic())):
            try:
                data = self.fetch()
            except (OSError, ValueError):
                # The last applied measurements expire on their original clocks.
                pass
            else:
                with self.lock:
                    self.latest = data
            due = next_slot(due, self.period, time.monotonic())

    def take(self):
        with self.lock:
            data, self.latest = self.latest, None
        return data

    def close(self):
        self.stopping.set()
        self.worker.join()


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
        fine = result.pop('odom_rpm', None)
        valid = (type(sample) is int and sample >= 0 and type(stamp) is int and
                 0 < stamp <= wall_ms+50 and isinstance(speeds,list) and len(speeds)==2
                 and all(type(v) in (int,float) and math.isfinite(v) for v in speeds)
                 and (gen is None or (type(mono) in (float,int) and 0 <= mono <= received*1000+1)))
        if valid:
            # Keep fractional feedback only if it matches this complete pair.
            # Older services still supply valid whole-RPM odometry.
            if not (isinstance(fine, list) and len(fine) == 2 and
                    all(type(x) in (int, float) and math.isfinite(x) and round(x) == r
                        for x, r in zip(fine, speeds))):
                fine = None
            candidate = (sample,stamp,mono,tuple(speeds),tuple(fine) if fine else None)
            prev = self.wheel
            if prev is not None:
                valid = candidate == prev or (sample > prev[0] and
                    (mono > prev[2] if gen is not None else stamp >= prev[1]))
        if valid:
            self.wheel = candidate
            result['rpm'] = list(speeds)
            if fine is not None:
                result['odom_rpm'] = list(fine)
        else:
            result.update(rpm=[],rpm_stamp_ms=None,rpm_sample_id=None,rpm_mono_ms=None)
        return result


class CpuLoad:
    """One-second deltas from Linux. Never read /proc from a control tick."""
    def __init__(self):
        self.last = None

    def update(self, lines, now, process, wall_ms):
        samples = {}
        for row in lines:
            parts = row.split()
            if not parts or not parts[0].startswith('cpu'):
                break
            # Guest time is included in user time. Idle and I/O wait are not busy.
            counters = list(map(int, parts[1:9]))
            if len(counters) != 8:
                return None
            samples[parts[0]] = (sum(counters), counters[3]+counters[4])
        prev, self.last = self.last, (samples, now, process)
        if (not prev or samples.keys()!=prev[0].keys() or len(samples)<2 or
                'cpu' not in samples or now<=prev[1] or process<prev[2]):
            return None
        pct = {}
        for name, (total, idle) in samples.items():
            elapsed = total-prev[0][name][0]
            rest = idle-prev[0][name][1]
            if elapsed<=0 or not 0<=rest<=elapsed:
                return None
            pct[name] = round(100*(elapsed-rest)/elapsed, 1)
        overall = pct.pop('cpu')
        return dict(cpuBusyPct=overall, cpuPeakCorePct=max(pct.values()),
                    cpuSupervisorPct=round(100*(process-prev[2])/(now-prev[1]),1),
                    cpuSampleMs=wall_ms,cpuWindowMs=round((now-prev[1])*1000))
