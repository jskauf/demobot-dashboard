"""Observe disagreement with a saved floor and independently test a correction.

No navigation, map writes or actuator access. The global search runs in a
different worker from the per-frame checks. Only the latter can confirm a fix.
"""
from collections import deque
from dataclasses import dataclass
import math
import statistics

from map_library import nearby, valid_pose
from map_matching import match_scan
from lidar_motion import midpoint_odom, motion_window
from wall_check import foreground_evidence, wall_check


def project(fix, old, new):
    """Transport a map pose by measured relative odometry in SE(2)."""
    yaw = math.remainder(fix[2] - old[2], math.tau)
    c, s = math.cos(yaw), math.sin(yaw)
    dx, dy = new[0] - old[0], new[1] - old[1]
    return [fix[0] + c*dx - s*dy, fix[1] + s*dx + c*dy,
            math.remainder(new[2] + yaw, math.tau)]


@dataclass(frozen=True)
class Frame:
    scan: dict
    geometry: dict
    pose: list
    odom: list
    raw_odom: list = None

    @property
    def stamp(self):
        return self.scan['stamp']


def fresh_frame(packet, scan, geometry, clock):
    """Reject old, unsynchronized or unavailable observations before matching."""
    pose, odom = packet.get('pose'), packet.get('odom_pose')
    stamp = scan.get('stamp')
    if (not valid_pose(pose) or not valid_pose(odom) or not packet.get('wheels_online')
            or type(scan.get('id')) is not int or scan['id'] <= 0
            or not isinstance(stamp, (int, float)) or not -.02 <= clock - stamp <= .35):
        return None
    # The bridge restamps map -> odometry slightly into the future. The
    # composed base pose and measured odometry must agree with the scan.
    for key, skew in [('pose_stamp_ms', .20), ('odom_stamp_ms', .20),
                      ('map_odom_stamp_ms', .75), ('pose_received_ms', .45)]:
        value = packet.get(key)
        if not isinstance(value, (int, float)) or not abs(value / 1000 - stamp) <= skew:
            return None
    raw = packet.get('raw_odom_pose')
    synced = packet['pose_stamp_ms'] == packet['odom_stamp_ms'] == round(stamp * 1000)
    return Frame(scan, geometry, list(pose), list(odom),
                 list(raw) if synced and valid_pose(raw) else None)


@dataclass(frozen=True)
class Candidate:
    pose: list
    odom: list
    first_stamp: float
    last_stamp: float
    last_id: int


class GlobalVotes:
    """Worker-local state. All three proposals must be independent global fits."""
    def __init__(self):
        self.votes = []

    def add(self, grid, frame):
        if self.votes:
            last = self.votes[-1][1]
            if frame.stamp <= last.stamp or frame.scan['id'] <= last.scan['id']:
                return None
            if frame.stamp - self.votes[0][1].stamp > 4.:
                self.votes.clear()
        fit = match_scan(grid, frame.scan, frame.geometry, degrees_per_bin=.5)
        q = fit.get('pose')
        if (fit['status'] != 'matched' or fit['rays'] < 60 or fit['margin'] < .10
                or not valid_pose(q) or nearby(q, frame.pose, .18, .12)
                or wall_check(grid, frame.scan, frame.geometry, q)['state'] != 'agree'):
            self.votes.clear()
            return None
        previous = [project(p, f.odom, frame.odom) for p, f in self.votes]
        if not all(nearby(p, q, .10, .08) for p in previous):
            self.votes.clear()
        self.votes.append((q, frame))
        if len(self.votes) < 3:
            return None
        poses = previous + [q]
        fixed = [statistics.median(p[i] for p in poses) for i in range(2)]
        offset = statistics.median(math.remainder(p[2] - q[2], math.tau) for p in poses)
        fixed.append(math.remainder(q[2] + offset, math.tau))
        result = Candidate(fixed, frame.odom, self.votes[0][1].stamp,
                           frame.stamp, frame.scan['id'])
        self.votes.clear()
        return result


def residual_conflict(result):
    """A partial correction can reduce the median miss without restoring wall agreement."""
    support, median = result.get('support'), result.get('median')
    return (result['state'] == 'uncertain' and (result.get('known') or 0) >= 60
            and (result.get('sectors') or 0) >= 3
            and support is not None and 0 <= support < .45
            and median is not None and .12 < median < math.inf)


class DriftReview:
    """Single-owner fast path. A new epoch invalidates any in-flight search."""
    def __init__(self):
        self.background = deque(maxlen=2)
        self.recent = deque(maxlen=5)
        self.drift = False
        self.good = 0
        self.last = None
        self.cancel_search()

    def cancel_search(self):
        self.epoch = object()
        self.candidate = None
        self.checks = []

    def interrupt(self):
        self.background.clear()
        self.recent.clear()
        self.good = 0
        self.cancel_search()
        return dict(state='unavailable', drift=self.drift, confirmed=False,
                    rays=0, known=0, hits=0, sectors=0, support=None, median=None,
                    pose=None, odom=None, stamp=None, scan_id=None)

    def _foreground(self, grid, frame, result):
        # Use independently observed background at this stopped pose only.
        # Do not transfer evidence across a map reload, translation or turn.
        history = self.background
        if history:
            prior, reference, _ = history[0]
            if (reference is not grid or frame.stamp-prior.stamp > 1.5
                    or not nearby(prior.odom, frame.odom, .015, .015)
                    or not nearby(prior.pose, frame.pose, .025, .02)):
                history.clear()
        support = result.get('support')
        if (support is None or result.get('known', 0) < 60 or result.get('sectors', 0) < 3
                or self.drift):
            history.clear()
            return
        if len(history) == 2 and support < min(h[2] for h in history)-.08:
            info = foreground_evidence(grid, frame.scan, frame.geometry, frame.pose,
                                       [h[0].scan for h in history])
            if info:
                result.update(info)
                # Only suppress a new disagreement vote when enough distinct
                # unoccluded walls independently agree. A real shift, sparse
                # view or persistent obstruction keeps its normal handling.
                if (result['state'] == 'disagree' and info['visible_state'] == 'agree'
                        and info['matching_sectors'] >= 3):
                    result.update(raw_state='disagree', state='uncertain')
                return
        if support >= .55 and result['state'] in ('agree', 'uncertain'):
            history.append((frame, grid, support))

    def observe(self, grid, frame):
        if frame is None:
            return self.interrupt()
        if self.last:
            if (frame.stamp <= self.last.stamp or
                    frame.scan['id'] <= self.last.scan['id']):
                return None
            # A gap or a discontinuity in the relative motion breaks the
            # chain even if the reported transform still disagrees.
            dt = frame.stamp - self.last.stamp
            if (dt > .85 or not nearby(self.last.odom, frame.odom, .08 + dt, .15 + 3*dt)
                    or not nearby(project(self.last.pose, self.last.odom, frame.odom),
                                  frame.pose, .18, .12)):
                self.interrupt()
        self.last = frame
        result = wall_check(grid, frame.scan, frame.geometry, frame.pose)
        self._foreground(grid, frame, result)
        state = result['state']
        # Only a full sequence of strict disagreements may latch drift.
        # A partial SLAM correction may improve the median to 12–15 cm
        # while most rays still miss. Keep verifying against the saved
        # floor in that case without reclassifying the reported scan.
        evidence = 'residual' if self.drift and residual_conflict(result) else state
        self.recent.append((frame.stamp, evidence))
        bad = [ts for ts, status in self.recent if status == 'disagree']
        if len(bad) >= 4 and .26 <= bad[-1] - bad[0] <= 2.:
            self.drift = True
        self.good = self.good + 1 if state == 'agree' else 0
        if self.good >= 6:
            self.drift = False
        result.update(drift=self.drift, confirmed=False, stamp=frame.stamp,
                      scan_id=frame.scan['id'], pose=frame.pose, odom=frame.odom)
        if not self._can_review():
            self.cancel_search()
        elif self.candidate:
            self.verify(grid, frame, result)
        return result

    def _can_review(self):
        conflict = ('disagree', 'residual')
        if not self.drift or not self.recent or self.recent[-1][1] not in conflict:
            return False
        bad = [ts for ts, state in self.recent if state in conflict]
        return len(bad) >= 4 and .26 <= bad[-1] - bad[0] <= 2.

    def searching(self):
        return not self.candidate and self._can_review()

    def verify(self, grid, frame, result):
        """Reproject a frozen hypothesis. Never refine it on held-out scans."""
        candidate = self.candidate
        if (frame.stamp <= candidate.last_stamp or frame.scan['id'] <= candidate.last_id
                or frame.stamp - candidate.first_stamp > 6.):
            self.cancel_search()
            return
        q = project(candidate.pose, candidate.odom, frame.odom)
        fit = match_scan(grid, frame.scan, frame.geometry, seed=q,
                         verify=True, degrees_per_bin=.5)
        if (fit['status'] != 'matched' or fit['rays'] < 60 or fit['score'] < .60
                or nearby(q, frame.pose, .18, .12)
                or wall_check(grid, frame.scan, frame.geometry, q)['state'] != 'agree'):
            self.cancel_search()
            return
        self.checks.append(fit['score'])
        if len(self.checks) >= 6:
            result.update(confirmed=True, proposal=q, heldout=min(self.checks),
                          shift=math.dist(q[:2], frame.pose[:2]),
                          yaw=math.degrees(math.remainder(q[2] - frame.pose[2], math.tau)))
            self.cancel_search()


def at_scan_time(packet, history, stamp, period=None):
    """Interpolate only within a continuous, same-session TF sample pair.

    Keep the newest status flags and receipt time. No extrapolation, and
    never substitute historical data for a missing or delayed current pose.
    """
    target = stamp * 1000
    latest = packet.get('pose_stamp_ms')
    if (not latest or not 0 <= latest-target <= 200 or
            latest != packet.get('odom_stamp_ms') or not packet.get('wheels_online') or
            not valid_pose(packet.get('pose')) or not valid_pose(packet.get('odom_pose'))):
        return packet
    for a,b in zip(reversed(history[:-1]),reversed(history[1:])):
        ta,tb = a.get('pose_stamp_ms'),b.get('pose_stamp_ms')
        if not ta or not tb or not ta <= target <= tb:
            continue
        if (not 0 < tb-ta <= 110 or any(
                s['pose_stamp_ms'] != s.get('odom_stamp_ms') or not s.get('wheels_online') or
                not valid_pose(s.get('pose')) or not valid_pose(s.get('odom_pose')) for s in (a,b))
                or not nearby(a['odom_pose'],b['odom_pose'],.10,.30)
                or not nearby(project(a['pose'],a['odom_pose'],b['odom_pose']),b['pose'],.06,.06)):
            return packet
        f = (target-ta)/(tb-ta)
        def blend(u,v):
            return [u[0]+f*(v[0]-u[0]),u[1]+f*(v[1]-u[1]),
                    math.remainder(u[2]+f*math.remainder(v[2]-u[2],math.tau),math.tau)]
        raw = [row.get('raw_odom_pose') for row in (a,b)]
        extra = {}
        if 'raw_odom_pose' in packet:
            extra['raw_odom_pose'] = blend(*raw) if all(valid_pose(v) for v in raw) and nearby(*raw,.10,.30) else None
        odom = blend(a['odom_pose'],b['odom_pose'])
        if period is not None:
            # Same bracket (including recovered wheel samples) as the route
            # worker. The caller has already restricted history to one reset.
            anchor = midpoint_odom(motion_window(((0,p) for p in history),0,target,period))
            if anchor is None or not nearby(anchor,odom,.025,.06):
                return packet
            odom = list(anchor)
        # Rewind measured travel in the current map frame. Interpolating
        # map x/y across a TF update smears stationary walls. The separately
        # reported latest map->odom transform can be future-dated.
        pose = project(packet['pose'],packet['odom_pose'],odom)
        if not nearby(pose,blend(a['pose'],b['pose']),.06,.06):
            return packet
        return dict(packet,**extra,pose=pose, odom_pose=odom,
                    pose_stamp_ms=round(target),odom_stamp_ms=round(target))
    return packet
