"""RPM selection for a locally tested scanner. No wheel commands."""
from collections import deque
import json
import math
from pathlib import Path
from statistics import median


class ScanRate:
    SETTLE = 2.
    HOLD = {'D': 3., 'N': 1.5, 'F': .35}

    def __init__(self, allowed=(), *, c1=False):
        self.allowed = set(allowed) & {'D', 'F'}
        self.c1 = c1
        self.mode = 'N'
        self.since = self.candidate = self.candidate_since = None
        self.periods = deque(maxlen=5)
        self.retries = 0
        self.failed = False

    @classmethod
    def load(cls, root):
        try:
            config = json.loads((Path(root)/'lidar_rates.json').read_text())
            if isinstance(config, dict) and isinstance(config.get('tested'), list):
                driver = config.get('controller', 'sdk')
                if driver in ('sdk', 'c1-serial'):
                    return cls(config['tested'], c1=driver == 'c1-serial')
        except (ValueError, OSError, TypeError):
            pass
        return cls()

    @property
    def rpm(self):
        return {'D': 540 if self.c1 else 480, 'N': 600, 'F': 720}[self.mode]

    @property
    def measured(self):
        return 60 / median(self.periods) if len(self.periods) == 5 else None

    @property
    def verified(self):
        # Permit one noisy revolution, but distinguish 9 Hz from 10 Hz.
        return len(self.periods) == 5 and sum(
            abs(p*self.rpm/60 - 1) <= .045 for p in self.periods) >= 4

    def request(self, now, mode):
        self.retries = self.retries+1 if mode == self.mode else 0
        self.since, self.mode = now, mode
        self.periods.clear()
        return mode.encode('ascii')

    def update(self, now, wall_ms, drive, period):
        if self.since is None:
            self.since = now
        # Only actual scan intervals count. Never infer success from the
        # serial write, or from a default period substituted after a gap.
        if math.isfinite(period) and .06 <= period <= .14:
            self.periods.append(period)
        else:
            self.periods.clear()
        fresh = (drive and drive.get('online') and not drive.get('fault') and
                 isinstance(drive.get('rpm_stamp_ms'),(float,int)) and
                 -20 <= wall_ms-drive['rpm_stamp_ms'] <= (300 if drive.get('armed') else 850) and
                 isinstance(drive.get('rpm'),(list,tuple)) and len(drive['rpm'])==2 and
                 all(isinstance(x,(int,float)) and math.isfinite(x) for x in drive['rpm']))
        goal = 'N'
        if fresh:
            left,right = drive['rpm']
            if drive.get('armed') is False and left==right==0 and 'D' in self.allowed:
                goal = 'D'
            elif drive.get('armed') is True and 'F' in self.allowed:
                fast = max(abs(left),abs(right))
                turn = abs(left-right)
                if fast >= 35 or turn >= 16 or (self.mode=='F' and (fast>=26 or turn>=10)):
                    goal = 'F'
        if goal != self.candidate:
            self.candidate,self.candidate_since = goal,now

        # Never keep a parked rate on arming or a fast rate on stale feedback.
        if self.mode != 'N' and (not fresh or (self.mode == 'D' and goal != 'D')
                                 or (self.mode == 'F' and not drive.get('armed'))):
            return self.request(now, 'N')
        if self.failed:
            return
        if self.verified:
            self.since, self.retries = now, 0
        if goal != self.mode and now-self.candidate_since >= self.HOLD[goal]:
            if goal == 'N' or self.verified:
                return self.request(now, goal)
        if not self.verified and now-self.since >= self.SETTLE:
            if self.measured is None:
                if self.mode != 'N':
                    return self.request(now, 'N')
                return
            if self.mode != 'N' and goal != self.mode:
                return self.request(now, 'N')
            if self.retries < (2 if self.mode == 'N' else 1):
                return self.request(now, self.mode)
            if self.mode != 'N':
                self.allowed.discard(self.mode)
                return self.request(now, 'N')
            # No acknowledgement at nominal after two resends. Continue
            # publishing real scans but do not oscillate or flood the UART.
            self.allowed.clear()
            self.failed = True


class MappingSweeps:
    """Fill missing mapping bins between consistent neighbors only at rest.

    Uses unmodified raw sweeps, never earlier fused data. No history enters
    the live obstacle, pose verification or control streams.
    """
    def __init__(self):
        self.history = []

    def update(self, scan, ranges, still):
        stamp=scan['stamp']
        if not still:
            self.history.clear()
            return {}
        if self.history and not .065 <= stamp-self.history[-1][0] <= .14:
            self.history.clear()
        extra = {}
        for previous,old in reversed(self.history):
            if stamp-previous > .26:
                continue
            for i,r in enumerate(old):
                if i in extra or math.isfinite(ranges[i]) or not .12<=r<=6.:
                    continue
                # Demand returns on both sides in this sweep. Never span
                # a depth edge, a masked region or an unobserved sector.
                left = next((ranges[(i-n)%len(ranges)] for n in (1,2) if math.isfinite(ranges[(i-n)%len(ranges)])),None)
                right = next((ranges[(i+n)%len(ranges)] for n in (1,2) if math.isfinite(ranges[(i+n)%len(ranges)])),None)
                if left is not None and right is not None and max(abs(r-left),abs(r-right)) <= .06:
                    extra[i]=r
        self.history = self.history[-1:]+[(stamp,tuple(ranges))]
        return extra


def stable_pose(drive, mapping, gyro, now, wall_ms):
    odom = mapping.get('odom_pose')
    if not (drive and drive.get('online') and not drive.get('fault') and drive.get('armed') is False
            and drive.get('rpm')==[0,0] and 0<=wall_ms-(drive.get('rpm_stamp_ms') or 0)<800
            and mapping.get('wheels_online') and not mapping.get('reset',{}).get('pending')
            and 0<=wall_ms-(mapping.get('odom_stamp_ms') or 0)<150
            and gyro and 0<=now-gyro['stamp']<.12 and abs(gyro['rate'])<.015
            and odom and all(math.isfinite(k) for k in odom)):
        return None
    return [mapping['reset']['ticket'], *odom]
