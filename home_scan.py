"""Read-only comparison of the parked LiDAR views at the ends of a loop."""
from dataclasses import dataclass, replace
from itertools import combinations
import math

import numpy as np
from scipy.optimize import minimize
from scipy.spatial import cKDTree

from map_matching import scan_points


@dataclass(frozen=True)
class View:
    ticket: int
    pose: tuple
    scans: tuple
    geometry: dict


def _near(a, b, meters, radians):
    return (math.dist(a[:2], b[:2]) <= meters and
            abs(math.remainder(a[2]-b[2], math.tau)) <= radians)


def parked_view(rows, ticket, now, geometry):
    """Use only a contiguous tail of fresh, independently timed stationary sweeps."""
    scans = []
    if ticket is None or 'lidar' not in geometry:
        return None
    for epoch, scan, drive, packet in reversed(rows):
        if epoch != ticket or not scan or not drive or not packet:
            break
        stamp = scan.get('stamp') or 0
        pose, odom = packet.get('pose'), packet.get('odom_pose')
        if (not scan.get('slot_count') or not .06 <= (scan.get('period') or 0) <= .14
                or not drive.get('online') or drive.get('rpm') != [0, 0]
                or not packet.get('wheels_online') or not pose or not odom
                or not all(len(a) == 3 and all(math.isfinite(v) for v in a) for a in (pose, odom))
                or abs(stamp*1000-(drive.get('rpm_stamp_ms') or 0)) > 180
                or abs(stamp*1000-(packet.get('odom_stamp_ms') or 0)) > 150
                or abs(stamp*1000-(packet.get('pose_stamp_ms') or 0)) > 300):
            break
        if not scans:
            if not 0 <= now-stamp <= .25:
                return None
            last, wheels = tuple(pose), tuple(odom)
        elif (not .05 <= scans[-1]['stamp']-stamp <= .18 or not _near(odom, wheels, .005, .01)):
            break
        scans.append(scan)
    return View(ticket, last, tuple(reversed(scans)), geometry) if len(scans) >= 3 else None


def _sweeps(view):
    mount = view.geometry['lidar']
    groups = []
    for scan in view.scans:
        points = scan_points(scan, view.geometry, degrees_per_bin=.5)
        x, y = (points - [mount['x'], mount['y']]).T
        angles = np.arctan2(y, x)
        keep = (np.abs(angles) <= math.radians(70)) & (np.hypot(x, y) >= .18)
        if keep.sum() < 30 or np.ptp(angles[keep]) < math.radians(65):
            return None
        groups.append(points[keep])
    # Compare individual sweeps before pooling. One moving surface can be
    # hidden by the majority of static returns in a combined cloud.
    first = cKDTree(groups[0])
    for group in groups[1:]:
        if (np.mean(first.query(group)[0] < .04) < .70 or
                np.mean(cKDTree(group).query(groups[0])[0] < .04) < .70):
            return None
    return groups


def _cloud(view):
    groups = _sweeps(view)
    return np.vstack(groups) if groups else None


def _rotation(angle):
    c, s = math.cos(angle), math.sin(angle)
    return np.array([[c, s], [-s, c]])


def _inverse(offset):
    return np.r_[-offset[:2] @ _rotation(-offset[2]), -offset[2]]


def _fit(reference, probe, seed):
    variance, axes = np.linalg.eigh(np.cov(reference.T))
    # Even a perfect score on a featureless wall leaves translation along it unknown.
    if variance[0] < .05**2:
        return None
    tree = cKDTree(reference)

    def distances(x):
        return tree.query(probe @ _rotation(x[2]) + x[:2], distance_upper_bound=.075)[0]

    def score(x):
        return np.sqrt(np.mean(np.minimum(.075, distances(x))**2))

    simplex = seed + np.vstack([np.zeros(3), np.diag([.023, .023, .012])])
    fit = minimize(score, seed, method='Nelder-Mead',
                   options=dict(initial_simplex=simplex, maxiter=160, xatol=1e-5, fatol=1e-6))
    coverage = float(np.mean(distances(fit.x) < .03))
    if not fit.success or coverage < .70 or not _near(fit.x, seed, .08, math.radians(5)):
        return None
    # Reject a flat wall or repeated geometry that looks as good when slid
    # along its length. Probe the locally weakest axis as well as radial offsets.
    axis = axes[:, -1]
    directions = [axis, -axis, *_DIRECTIONS]
    if any(score(fit.x + np.r_[direction*.05, 0]) <= fit.fun+.002 for direction in directions):
        return None
    if any(score(fit.x + [0, 0, math.radians(yaw)]) <= fit.fun+.002 for yaw in (-3, 3)):
        return None
    return fit.x, coverage


_DIRECTIONS = np.array([(math.cos(i*math.pi/8), math.sin(i*math.pi/8)) for i in range(16)])


def compare_clouds(a, b, home, settled, *, include_transform=False):
    """Estimate the offset in the start frame, with reciprocal matching."""
    seed = np.r_[(np.array(settled[:2])-home[:2]) @ _rotation(-home[2]),
                 math.remainder(settled[2]-home[2], math.tau)]
    if a is None or b is None or not _near(seed, (0, 0, 0), .15, math.radians(12)):
        return dict(state='inconclusive', reason='Insufficient view or outside local search')
    forward = _fit(a, b, seed)
    backward = _fit(b, a, _inverse(seed))
    if not forward or not backward or not _near(forward[0], _inverse(backward[0]), .015, math.radians(1)):
        return dict(state='inconclusive', reason='Ambiguous or changed surroundings')
    x = (forward[0] + _inverse(backward[0]))*.5
    radius = math.hypot(*x[:2])
    delta = math.dist(x[:2], seed[:2])
    review = (radius > .05 or abs(x[2]) > math.radians(5)
              or not _near(seed, (0, 0, 0), .05, math.radians(5))
              or not _near(x, seed, .015, math.radians(1)))
    result = dict(state='review' if review else 'agrees', scanCm=round(100*radius, 2),
                  scanDeg=round(math.degrees(abs(x[2])), 2), differenceCm=round(100*delta, 2),
                  overlap=round(min(forward[1], backward[1]), 3))
    if include_transform:
        result['transform'] = x
    return result


def compare_home(before, after, ticket, home, settled):
    if (not before or not after or before.ticket != ticket or after.ticket != ticket
            or before.geometry != after.geometry or not _near(before.pose, home, .02, .02)
            or not _near(after.pose, settled, .02, .02)
            or before.scans[-1]['stamp'] >= after.scans[0]['stamp']):
        return dict(state='inconclusive', reason='No matching pair of parked views')
    # Match non-overlapping return windows to the same pre-drive reference.
    # Keep the original reference size and test stability across *all* return
    # sweeps before splitting, so a changing surface cannot hide at a boundary.
    count = len(after.scans)
    groups = min(3, count // 3)
    stats = dict(groups=groups, sweeps=count)
    if groups < 2:
        return dict(state='inconclusive', reason='Need two parked scan groups', **stats)
    reference = _cloud(replace(before, scans=before.scans[-5:]))
    sweeps = _sweeps(after)
    if reference is None or sweeps is None:
        return dict(state='inconclusive', reason='Unstable or incomplete parked view', **stats)

    checks = []
    for i in range(groups):
        points = np.vstack(sweeps[i*count//groups:(i+1)*count//groups])
        check = compare_clouds(reference, points, home, settled, include_transform=True)
        if check['state'] == 'inconclusive':
            return {**check, **stats}
        checks.append(check)
    # Compare signed transforms. Two offsets of equal magnitude may actually
    # be on opposite sides of Home. Use the reciprocal-fit limits here too.
    pairs = list(combinations([c['transform'] for c in checks], 2))
    stats.update(spreadCm=round(100*max(math.dist(a[:2], b[:2]) for a, b in pairs), 2),
                 spreadDeg=round(math.degrees(max(abs(math.remainder(a[2]-b[2], math.tau))
                                                  for a, b in pairs)), 2))
    if any(not _near(a, b, .015, math.radians(1)) for a, b in pairs):
        return dict(state='inconclusive', reason='Parked scan groups disagree', **stats)
    # Report typical distances but retain a review from any single fit.
    return dict(state='review' if any(c['state'] == 'review' for c in checks) else 'agrees',
                overlap=min(c['overlap'] for c in checks),
                **{key: round(float(np.median([c[key] for c in checks])), 2)
                   for key in ('scanCm', 'scanDeg', 'differenceCm')}, **stats)
