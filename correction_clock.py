"""Measure scan age from accepted SLAM measurements, never from refreshed TF stamps."""
from collections import deque
import math


def transport(pose, odom, current):
    a = pose[2]-odom[2]
    c,s = math.cos(a), math.sin(a)
    x,y = current[0]-odom[0],current[1]-odom[1]
    return [pose[0]+c*x-s*y, pose[1]+s*x+c*y,math.remainder(a+current[2],math.tau)]


class CorrectionClock:
    """Join /pose to map->odom through the measured odom pose at scan capture.

    TF and /pose can arrive in either order. An unmatched or skipped result
    is unknown, never attributed to a newer scan that happened to arrive.
    """
    def __init__(self):
        self.fixes = deque(maxlen=12)
        self.current = self.seen = None
        self.after = 0

    def reset(self, now):
        self.fixes.clear()
        self.current = self.seen = None
        self.after = now

    def observe(self, scan_ms, arrival_ms, pose, odom):
        if (not self.after < scan_ms <= arrival_ms or
                (self.fixes and scan_ms <= self.fixes[-1][0]) or
                not all(math.isfinite(v) for v in (*pose,*odom))):
            return
        self.fixes.append((scan_ms,arrival_ms,pose,odom))

    def sample(self, tf, now):
        if not tf:
            return {}
        if self.current != tf:
            self.current, self.seen = tf[:], now
        for stamp,received,pose,odom in reversed(self.fixes):
            if stamp>now:
                continue
            p=transport(tf,(0,0,0),odom)
            if math.dist(p[:2],pose[:2])<=.001 and abs(math.remainder(p[2]-pose[2],math.tau))<=.0005:
                return dict(slam_scan_ms=stamp,slam_result_ms=received,
                            slam_latency_ms=received-stamp,slam_age_ms=now-stamp,
                            slam_tf_seen_ms=self.seen)
        return {}


class FrameReview:
    """Track frame corrections separate from odometry. No change to the raw pose.

    The position worker compares the two hypotheses with held-out scans.
    A large change makes the waypoint controller hold until it has independent
    evidence and a new plan. Normal travel never waits for a background job.
    """
    def __init__(self):
        self.key=self.anchor=self.pending=None
        self.number=0

    def update(self, key, info, status, now):
        if key!=self.key:
            self.key,self.anchor,self.pending=key,None,None
        p,o,t=info.get('pose'),info.get('odom_pose'),info.get('pose_stamp_ms')
        if (not key or not p or not o or not info.get('wheels_online') or
                not t or t!=info.get('odom_stamp_ms') or not 0<=now-t<250):
            self.anchor=None
            return
        a=self.anchor
        if a and 0<t-a[0]<=200:
            predicted=transport(a[1],a[2],o)
            dx,dy=p[0]-predicted[0],p[1]-predicted[1]
            along=abs(dx*math.cos(predicted[2])+dy*math.sin(predicted[2]))
            size=math.hypot(dx,dy)
            yaw=abs(math.remainder(p[2]-predicted[2],math.tau))
            if along>.03 or size>.06 or yaw>.06:
                # Multiple samples of the same interpolated TF refer to one
                # original frame. Require new evidence after its final change.
                self.number+=1
                before=(self.pending['before'] if self.pending and not self.pending['ok']
                        and t-self.pending['stamp']<250 else [a[1],a[2]])
                self.pending=dict(id=self.number,stamp=t,before=before,ok=False)
                self.anchor=None
        if not self.anchor or t-self.anchor[0]>=150 or t<self.anchor[0]:
            self.anchor=(t,p,o)
        h=self.pending
        if not h:
            return
        if now-h['stamp']>3200:
            self.pending=None
            return
        proof=status.get('frameProof') if isinstance(status,dict) else None
        if (proof and proof['id']==h['id'] and proof['key']==key and
                h['stamp']<proof['stamp']*1000<=now and now-proof['stamp']*1000<=350 and
                not status.get('drift') and not status.get('wallConflict')):
            expected=transport(proof['pose'],proof['odom'],o)
            if (math.dist(expected[:2],p[:2])<=.012 and
                    abs(math.remainder(expected[2]-p[2],math.tau))<=.015):
                h.setdefault('started',now)
                h['checked']=round(proof['stamp']*1000)
        h['ok']=bool('checked' in h and 0<=now-h['checked']<=350 and
                     isinstance(status,dict) and not status.get('drift') and
                     not status.get('wallConflict') and
                     (status.get('frameVote') or {}).get('ok'))
        before=transport(*h['before'],o)
        # Blend the frame only. Measured wheel motion passes through immediately.
        # Raw pose remains authoritative for obstacles, planning and arrival.
        if h['ok']:
            phase=min(1.,max(0.,(now-h['started'])/250.))
            fraction=phase*phase*(3.-2.*phase)
            h['steering']=[before[i]+fraction*(p[i]-before[i]) for i in (0,1)]
            h['steering'].append(math.remainder(before[2]+fraction*math.remainder(p[2]-before[2],math.tau),math.tau))
            h['settled']=phase>=1.
        else:
            h.pop('started',None)
            h.pop('steering',None)
            h['settled']=False
        # Immutable snapshot for IPC. No unsynchronized references to the tracker.
        info['frame_review']=dict(h)


class WallVotes:
    """Promote only repeated support from independent, aligned scan midpoints."""
    def __init__(self):
        self.clear()

    def clear(self):
        self.previous=None

    def add(self, number, frame, check):
        if not check.get('ok'):
            self.clear()
            return
        candidate=dict(id=number,scan=frame.scan['id'],stamp=frame.stamp,
                       pose=frame.pose,odom=frame.odom,source=check['source'])
        old=self.previous
        self.previous=candidate
        if not old or number!=old['id'] or old['source']!=candidate['source']:
            return
        if not (candidate['scan']>old['scan'] and .045<=frame.stamp-old['stamp']<=.4):
            return
        expected=transport(old['pose'],old['odom'],frame.odom)
        if (math.dist(expected[:2],frame.pose[:2])<=.012 and
                abs(math.remainder(expected[2]-frame.pose[2],math.tau))<=.015):
            return candidate
