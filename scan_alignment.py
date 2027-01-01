"""Incremental travel calibration and local drift observation, outside the drive loop."""
from collections import deque
from dataclasses import dataclass
import math
import statistics

import numpy as np
from scipy.optimize import minimize
from scipy.spatial import cKDTree

from drift_review import project
from map_alignment import rotation, wall_distances
from map_matching import scan_points
from travel_model import MAX_BIAS
from wall_check import ray_evidence, summarize


@dataclass
class Sweep:
    frame: object
    points: np.ndarray

    @property
    def raw(self):
        return self.frame.raw_odom


def cloud(rows):
    last = rows[-1].raw
    return np.vstack([s.points @ rotation(s.raw[2]-last[2]) +
                      np.subtract(s.raw[:2], last[:2]) @ rotation(-last[2]) for s in rows])


def inverse(x):
    return np.r_[-x[:2] @ rotation(-x[2]), -x[2]]


def fit(a, b, seed):
    tree = cKDTree(a)

    def distance(x):
        return tree.query(b @ rotation(x[2]) + x[:2], distance_upper_bound=.085)[0]

    def rms(x):
        return np.sqrt(np.mean(np.minimum(.085, distance(x))**2))

    simplex = seed + np.vstack((np.zeros(3), np.diag([.02, .02, .008])))
    result = minimize(rms, seed, method='Nelder-Mead',
                      options=dict(initial_simplex=simplex, maxiter=120, xatol=.0002, fatol=1e-5))
    if not result.success or np.mean(distance(result.x) < .035) < .35:
        return None
    return result.x


def direction(before, after):
    """Travel direction in the raw wheel frame versus the scanner frame."""
    seed = np.array(project([0, 0, 0], before[-1].raw, after[-1].raw))
    if not .53 <= seed[0] <= 1.14 or abs(seed[1]) > .10 or abs(seed[2]) > .10:
        return None
    a, b = cloud(before), cloud(after)
    if any(np.min(np.linalg.eigvalsh(np.cov(c.T))) < .05**2 for c in (a, b)):
        return None
    u, v = fit(a, b, seed), fit(b, a, inverse(seed))
    if u is None or v is None:
        return None
    v = inverse(v)
    if math.dist(u[:2], v[:2]) > .02 or abs(u[2]-v[2]) > math.radians(1):
        return None
    z = (u+v)/2
    if (abs(z[2]-seed[2]) > math.radians(1.5) or
            abs(math.hypot(*seed[:2])-math.hypot(*z[:2])) > .045):
        return None
    for sign in (-1, 1):
        extra = fit(a, b, seed + np.array([0, sign*.04, sign*.01]))
        if extra is None or math.dist(u[:2], extra[:2]) > .02 or abs(u[2]-extra[2]) > .02:
            return None
    m = before[0].frame.geometry['lidar']
    lever = np.array([m['x'], m['y']])

    def yaw(x):
        offset = x[:2] + lever @ (rotation(x[2])-np.eye(2))
        return math.atan2(offset[1], offset[0])

    angle = yaw(seed)-yaw(z)
    return angle if abs(angle) <= MAX_BIAS else None


def score(grid, pts, pose):
    return float(np.mean(np.maximum(0, 1-wall_distances(grid, pts, pose)/.12)))


def local_fit(grid, rows, prior=None):
    """Small SE(2) search. This result can only become a diagnostic."""
    last = rows[-1].frame
    seed = np.array(last.pose)
    points = np.vstack([s.points @ rotation(s.frame.odom[2]-last.odom[2]) +
                        np.subtract(s.frame.odom[:2], last.odom[:2]) @ rotation(-last.odom[2]) for s in rows])
    axis = np.arange(-.20, .201, .04)
    xy = np.stack(np.meshgrid(axis, axis), axis=-1).reshape(-1, 2)
    xy = xy[np.linalg.norm(xy, axis=1) <= .201]
    sub = points[::max(1, len(points)//100)]
    best = None
    # Prefer continuity when a repeat of the same structure competes with
    # the previous hypothesis. Each candidate must still win on new rays.
    center = np.zeros(3) if prior is None else prior
    def penalty(delta):
        return .035 * np.minimum(1.,np.sum(((delta-center)/[.10,.10,.035])**2,axis=-1))
    for dh in np.radians(np.arange(-3, 4)):
        rays = sub @ rotation(dh+seed[2])
        dist = wall_distances(grid, (rays[None,:,:]+xy[:,None,:]).reshape(-1,2),
                              [*seed[:2], 0]).reshape(len(xy),-1)
        scores = np.maximum(0, 1-dist/.12).mean(axis=1)
        scores -= penalty(np.column_stack((xy,np.full(len(xy), dh))))
        j = np.argmax(scores)
        if best is None or best[0] < scores[j]:
            best = (scores[j], np.r_[xy[j], dh])
    x = best[1]
    simplex = x + np.vstack((np.zeros(3), np.diag([.015, .015, .006])))
    result = minimize(lambda u: 1-score(grid, points, seed+u)+penalty(u), x, method='Nelder-Mead',
                      options=dict(initial_simplex=simplex, xatol=.0005, fatol=.0001, maxiter=90))
    return seed+result.x


@dataclass
class Check:
    odom: list
    side: float
    gain: float
    valid: bool


def growing(checks):
    """Require worsening cross-track alignment over actual forward travel."""
    if len(checks)<11:
        return False
    last = checks[-1].odom
    for i in range(len(checks)-2, -1, -1):
        if math.dist(checks[i].odom[:2], last[:2]) >= 1.25:
            break
    else:
        return False
    recent = list(checks)[i:]
    if len(recent)<11 or not all(x.valid for x in recent[-5::2]):
        return False
    base = recent[0].odom
    ds = np.array([project([0,0,0], base, x.odom)[0] for x in recent])
    if ds[-1]<1.12 or ds[-1]>1.50 or min(np.diff(ds))<0:
        return False
    side = np.array([x.side for x in recent])
    slope, offset = np.polyfit(ds, side, 1)
    end = np.median(side[-3:])
    return bool(abs(end)>.05 and abs(slope*ds[-1])>.05 and end*slope>0 and
                abs(end)-abs(np.median(side[:3]))>.025 and
                np.median(abs(side-ds*slope-offset))<.015 and
                statistics.median(x.gain for x in recent)>.08)


def persistent_offset(checks):
    """Evidence for deferring floor edits only. Never grant a pose correction."""
    # Each candidate was checked against five subsequent, unseen sweeps.
    # Waiting for 1.25 m of growth can miss drift that then enters a bend.
    if len(checks) < 6:
        return False
    recent = list(checks)[-6:]
    if not all(q.valid for q in recent):
        return False
    sides = [q.side for q in recent]
    if min(sides)*max(sides) <= 0 or max(sides)-min(sides) > .045:
        return False
    motion = project([0,0,0], recent[0].odom, recent[-1].odom)
    return (motion[0] >= .20 and abs(motion[2]) < .10
            and abs(statistics.median(sides)) > .065
            and statistics.median(q.gain for q in recent) > .16)


def verify(grid, rows, proposal, origin):
    gains, known = [], []
    for sample in rows:
        f = sample.frame
        pos = project(proposal, origin.odom, f.odom)
        gains.append(score(grid, sample.points, pos)-score(grid, sample.points, f.pose))
        known.append(ray_evidence(grid, sample.points, f.pose)[0].sum())
    delta = proposal[:2]-origin.pose[:2]
    gain = statistics.mean(gains)
    side = float(delta @ rotation(-origin.pose[2])[:, 1])
    return Check(origin.odom, side, gain, bool(min(known)>=60 and min(gains)>0 and gain>.08
              and .05<=math.hypot(*delta)<=.20 and abs(proposal[2]-origin.pose[2])<math.radians(3)))


class Alignment:
    """All state belongs to one map session and a single observer thread."""
    def __init__(self):
        self.samples = deque(maxlen=7)
        self.updated = None
        self.last = None
        self.defer_edits = False
        self.break_chain()

    def break_chain(self):
        self.batch = []
        self.checks = deque(maxlen=60)
        self.previous = self.candidate = self.reference = None
        self.warn_count = 0
        self.recovered = 0

    def check_edits(self, grid, item):
        if not self.defer_edits and not persistent_offset(self.checks):
            return
        # Check the uncorrected pose against known walls. A better local fit
        # alone is insufficient, especially near repeated structure.
        points = item.points
        walls = summarize(points, *ray_evidence(grid, points, item.frame.pose))
        if not self.defer_edits:
            self.defer_edits = walls['state'] != 'unknown' and walls['median'] > .04
        else:
            # A turn can end the fitting window without resolving the drift.
            # Require two independent batches back in good agreement.
            good = walls['state'] == 'agree' and walls['median'] <= .03
            self.recovered = self.recovered+1 if good else 0
            if self.recovered >= 2:
                self.defer_edits = False
                self.recovered = 0

    def estimate(self, stamp):
        values = [v for t,v in self.samples if 0 <= stamp-t <= 300]
        if len(values)<2 or abs(values[-1]-values[-2])>math.radians(.8):
            return None
        center = statistics.median(values)
        if max(abs(v-center) for v in values[-2:]) > math.radians(.65):
            return None
        return center

    def observe(self, grid, frame):
        last = self.last
        if last and (last.stamp>=frame.stamp or last.scan['id']>=frame.scan['id']):
            return None
        self.last = frame
        prior_pose = project(last.pose,last.odom,frame.odom) if last else None
        if last and (frame.stamp-last.stamp>.24 or math.dist(prior_pose[:2], frame.pose[:2])>.035
                     or abs(math.remainder(prior_pose[2]-frame.pose[2], math.tau))>.035):
            self.break_chain()
        points = scan_points(frame.scan, frame.geometry, degrees_per_bin=.5)
        if len(points)<35 or not frame.raw_odom:
            self.break_chain()
            return None
        item = Sweep(frame, points)
        if self.reference is not None:
            rel = project([0,0,0], self.reference[-1].raw, item.raw)
            if abs(rel[2])>.10 or rel[0]<-.01 or frame.stamp-self.reference[-1].frame.stamp>18:
                self.break_chain()
        self.batch.append(item)
        if len(self.batch)<5:
            return None
        rows,self.batch = self.batch,[]
        if self.reference is None:
            self.reference = rows
        # Shorter independent stretches give an initial estimate. Then
        # increase the baseline to reduce sensitivity to endpoint noise.
        elif math.dist(self.reference[-1].raw[:2],item.raw[:2]) >= (
                .55 if self.estimate(frame.stamp) is None else .90):
            angle = direction(self.reference,rows)
            if angle is not None:
                self.samples.append((frame.stamp,angle))
                self.updated = frame.stamp
            self.reference = None
        if self.previous:
            old = self.previous
            motion = project([0,0,0],old.odom,frame.odom)
            if .018 < motion[0] < .26 and abs(motion[2])<.09:
                prior = None
                if self.candidate is not None:
                    self.checks.append(verify(grid,rows,self.candidate,old))
                    self.warn_count = self.warn_count+1 if growing(self.checks) else 0
                    if self.checks[-1].valid:
                        prior = np.subtract(project(self.candidate, old.odom, frame.odom), frame.pose)
                        prior[2] = math.remainder(prior[2], math.tau)
                self.candidate = local_fit(grid,rows,prior)
            else:
                self.candidate = None
                self.checks.clear()
                self.warn_count = 0
        self.previous = frame
        estimate = self.estimate(frame.stamp)
        self.check_edits(grid, item)
        protect = self.warn_count >= 2 and all(abs(q.side)>.10 for q in list(self.checks)[-2:])
        return dict(stamp=frame.stamp, pairs=len(self.samples), updated=self.updated,
                    travelDeg=None if estimate is None else round(math.degrees(estimate),3),
                    lateralCm=round(self.checks[-1].side*100,2) if self.checks else None,
                    growing=self.warn_count>=2, protectMap=protect or self.defer_edits)
