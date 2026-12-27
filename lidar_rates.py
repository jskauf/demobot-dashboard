"""RPM selection for a locally tested scanner. No wheel commands."""
import json
import math
from pathlib import Path


class ScanRate:
    def __init__(self, allowed=()):
        self.allowed = set(allowed) & {'D','F'}
        self.mode = 'N'
        self.since = self.candidate = self.candidate_since = None
        self.misses = 0

    @classmethod
    def load(cls, root):
        try:
            config = json.loads((Path(root)/'lidar_rates.json').read_text())
            if isinstance(config, dict) and isinstance(config.get('tested'),list):
                return cls(config['tested'])
        except (ValueError, OSError, TypeError):
            pass
        return cls()

    @property
    def rpm(self):
        return {'D':480, 'N':600, 'F':720}[self.mode]

    def update(self, now, wall_ms, drive, period):
        # Verify settled frequency from revolution timestamps. Never deduce
        # a valid scan interval from the commanded motor speed alone.
        if self.mode!='N' and now-self.since > 2.0:
            healthy = math.isfinite(period) and abs(period*self.rpm/60-1) < .10
            self.misses = 0 if healthy else self.misses+1
            if self.misses>=3:
                self.allowed.discard(self.mode)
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
            elif drive.get('armed') and 'F' in self.allowed:
                fast = max(abs(left),abs(right))
                turn = abs(left-right)
                if fast >= 35 or turn >= 16 or (self.mode=='F' and (fast>=26 or turn>=10)):
                    goal = 'F'
        if goal != self.candidate:
            self.candidate,self.candidate_since = goal,now
        if self.mode==goal:
            return
        # Restore normal immediately on arming from dense mode, a stale
        # sensor, or failed RPM tracking. Delay all optional changes.
        immediate = not fresh or (self.mode!='N' and self.mode not in self.allowed)
        if self.mode=='D' and goal!='D':
            immediate=True
            goal='N'
        if not immediate and now-self.candidate_since < {'D':3.,'N':1.5,'F':.35}[goal]:
            return
        self.since,self.mode,self.misses = now,goal,0
        return goal.encode('ascii')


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
