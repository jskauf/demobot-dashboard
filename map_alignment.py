"""Propose a pose from independent live and saved SLAM grids, while parked."""
from dataclasses import dataclass
import math
import time

import numpy as np
from scipy.fft import irfft2, next_fast_len, rfft2
from scipy.ndimage import map_coordinates, maximum_filter
from scipy.optimize import minimize

from map_library import NeedsSeed, nearby, valid_pose


def rotation(yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, s], [-s, c]])


def turn_cloud(views, geometry):
    """Independent endpoints from this turn only, in the final robot frame."""
    from map_matching import scan_points
    if len(views) != 9 or abs(views[-1][0]-views[0][0]-math.tau) > .08:
        raise NeedsSeed('Incomplete 360° view')
    rows = [scan_points(scan, geometry, degrees_per_bin=.5) @ rotation(yaw-views[-1][0])
            for yaw, scan in views]
    points = np.concatenate(rows)
    # One vote per patch of wall, with a second independent fit beyond 2 m.
    radius = np.linalg.norm(points, axis=1)
    points = points[(radius >= 1.25) & (radius <= 6.)]
    cells = np.floor(points/.04).astype(int)
    _, ids = np.unique(cells[:,0]*512+cells[:,1], return_index=True)
    return {'origin': [0.,0.,0.], 'turn_points': points[ids]}


def wall_points(live, pose):
    """Sample occupied cells in the robot frame, independent of pixel density."""
    if "turn_points" in live:
        return live["turn_points"]
    ox, oy, yaw = live['origin']
    center = (np.asarray(pose[:2]) - [ox, oy]) @ rotation(-yaw)
    res = live['res']
    # Bound the work even if an old map extends far past sensor range.
    left, bottom = np.maximum(0, np.floor((center - 6)/res).astype(int))
    right, top = np.maximum(0, np.ceil((center + 6)/res).astype(int))
    y, x = np.nonzero(live['distance'][bottom:top, left:right] == 0)
    p = (np.column_stack((x + left, y + bottom)) + .5)*res - center
    radius = np.linalg.norm(p, axis=1)
    p = p[(radius >= .45) & (radius <= 6.)]
    cells = np.floor(p / .04).astype(int)
    _, indexes = np.unique(cells[:, 0]*512 + cells[:, 1], return_index=True)
    if len(indexes) > 1200:
        indexes = indexes[np.linspace(0, len(indexes)-1, 1200, dtype=int)]
    return p[indexes] @ rotation(yaw - pose[2])


def sectors(points):
    angles = np.arctan2(points[:, 1], points[:, 0]) % math.tau
    counts, _ = np.histogram(angles, bins=8, range=(0, math.tau))
    return np.count_nonzero(counts >= 5)


def distinct(rows, limit):
    out = []
    for score, pose in sorted(rows, key=lambda row: -row[0]):
        if all(not nearby(pose, other, .26, math.radians(15)) for _, other in out):
            out.append((score, pose))
            if len(out) == limit:
                break
    return out


def coarse_matches(saved, points, check):
    """Cross-correlate each heading against all possible free robot centers."""
    res = saved['res']
    stride = max(1, round(.09/res), math.ceil(max(saved['free'].shape)/256))
    cell = stride*res
    start = stride//2
    field = saved['distance'][start::stride, start::stride]
    free = saved['free'][start::stride, start::stride]
    # Padding by the largest offset makes wrapped samples land on zeros.
    pad = 1 + math.ceil(np.linalg.norm(points, axis=1).max()/cell)
    shape = tuple(next_fast_len(n+pad, real=True) for n in field.shape)
    reference = rfft2(np.maximum(0, 1-field/max(.22, 2*cell)), s=shape)
    kernel = np.zeros(shape, dtype=np.float32)
    rows = []
    for degrees in range(-180, 180, 3):
        check()
        angle = math.radians(degrees)
        x, y = np.rint(points @ rotation(angle)/cell).astype(int).T
        kernel.fill(0)
        np.add.at(kernel, (y, x), 1/len(points))
        scores = irfft2(reference*rfft2(kernel).conj(), s=shape)
        scores = scores[:field.shape[0], :field.shape[1]] * free
        iy, ix = np.nonzero((scores == maximum_filter(scores, 5)) & (scores > 0))
        for i in np.argsort(scores[iy, ix])[-8:]:
            u, v = ix[i], iy[i]
            rows.append((float(scores[v, u]), [(u*stride+start+.5)*res,
                                                (v*stride+start+.5)*res, angle]))
    return distinct(rows, 16)


def align_grids(saved, live, pose, deadline, *, distant_only=False):
    """A unique wall match is only a seed. Live scan verification is mandatory."""
    if not all(valid_pose(p) for p in (pose, live['origin'], saved['origin'])):
        raise NeedsSeed('Missing grid transform')
    points = wall_points(live, pose)
    far = np.linalg.norm(points, axis=1) >= 2.
    if distant_only:
        points = points[far]
        far = np.ones(len(points), dtype=bool)
    if len(points) < 120 or far.sum() < 50 or sectors(points) < 5:
        raise NeedsSeed('Too little surrounding wall detail to align maps')

    def check():
        if time.monotonic() >= deadline:
            raise NeedsSeed('Map alignment timed out')

    res = saved['res']
    tol = max(.12, 2*res)

    def distances(p):
        xy = (points @ rotation(p[2]) + p[:2])/res - .5
        return map_coordinates(saved['distance'], xy.T[::-1], order=1, cval=1.)

    def cost(p, tolerance):
        return -np.maximum(0, 1-distances(p)/tolerance).mean()

    refined = []
    for _, start in coarse_matches(saved, points, check):
        check()
        p = np.asarray(start)
        for t in (1.5*tol, tol):
            simplex = np.vstack([p, p + np.diag([.03, .03, .015])])
            p = minimize(cost, p, args=(t,), method='Nelder-Mead',
                         options={'maxiter': 45, 'initial_simplex': simplex}).x
        x, y = np.floor(p[:2]/res).astype(int)
        height, width = saved['free'].shape
        if 0 <= x < width and 0 <= y < height and saved['free'][y, x]:
            refined.append((-float(cost(p, tol)), p.tolist()))
    check()
    ranked = distinct(refined, 2)
    if not ranked:
        raise NeedsSeed('No free position fits the live map')
    score, best = ranked[0]
    margin = score - (ranked[1][0] if len(ranked) > 1 else 0.)
    hits = distances(best) <= tol
    print('Distant map alignment' if distant_only else 'Map alignment', len(points), 'cells, score %.3f margin %.3f coverage %.3f distant %.3f'
          % (score, margin, hits.mean(), hits[far].mean()), flush=True)
    if score < .40 or hits.mean() < .60 or hits[far].mean() < .60 or sectors(points[hits]) < 5:
        raise NeedsSeed('Too few surrounding walls agree with the saved map')
    if margin < .075:
        raise NeedsSeed('Multiple positions fit the live map')
    ox, oy, yaw = saved['origin']
    xy = np.asarray(best[:2]) @ rotation(yaw) + [ox, oy]
    return [*xy.tolist(), math.remainder(best[2]+yaw, math.tau)]


class NarrowViewTie(NeedsSeed):
    """A single view did not separate locations. A wider independent view may."""


class ScanDisagreement(NeedsSeed):
    """A fit failure only. Time, movement and telemetry errors must propagate."""


@dataclass(frozen=True)
class WallMatch:
    pose: list
    instance: str
    odometry: list
    finished: float
    points: np.ndarray
    excluded: frozenset = frozenset()


def wall_distances(grid, points, pose):
    ox, oy, yaw = grid['origin']
    center = (np.asarray(pose[:2]) - [ox, oy]) @ rotation(-yaw)
    cells = (points @ rotation(pose[2]-yaw) + center)/grid['res'] - .5
    if 'wall_index' in grid:
        # Reproduce order-1 sampling of the dense distance transform using
        # just the four adjacent cells for each visible scan endpoint.
        height, width = grid['free'].shape
        inside = ((cells >= 0) & (cells <= [width-1, height-1])).all(axis=1)
        result = np.full(len(points), np.inf)
        base = np.floor(cells[inside])
        x, y = (cells[inside]-base).T
        corners = base[:, None, :] + [[0,0],[1,0],[0,1],[1,1]]
        d = grid['wall_index'].query(corners)[0].astype(np.float32)*grid['res']
        result[inside] = ((d[:,0]*(1-x)+d[:,1]*x)*(1-y) +
                          (d[:,2]*(1-x)+d[:,3]*x)*y).astype(np.float32)
        return result
    return map_coordinates(grid['distance'], cells.T[::-1], order=1, cval=np.inf)


def check_wall_pose(grid, points, pose):
    """Require broad support at the actual transform, including after ROS loads."""
    dist = wall_distances(grid, points, pose)
    tol = max(.12, 2*grid['res'])
    hit = dist <= tol
    return (len(points) >= 120 and hit.mean() >= .60 and sectors(points[hit]) >= 5 and
            np.maximum(0, 1-dist/tol).mean() >= .40)


class NoNearClutter(NeedsSeed):
    """The short-range-only fallback is inapplicable."""


def changed_sectors(grid, frames, pose):
    """Learn only persistent clusters in *known free* cells, before validation."""
    from map_matching import scan_points
    if len(frames) != 6 or len({scan.get('id') for scan, _ in frames}) != 6:
        raise NeedsSeed('Need distinct LiDAR scans for wall verification')
    votes = np.zeros(120, dtype=int)
    ox, oy, yaw = grid['origin']
    center = (np.asarray(pose[:2]) - [ox, oy]) @ rotation(-yaw)
    height, width = grid['free'].shape
    for scan, geometry in frames:
        pts, bins = scan_points(scan, geometry, with_bins=True)
        xy = pts @ rotation(pose[2]-yaw) + center
        x, y = np.floor(xy / grid['res']).astype(int).T
        known = (x >= 0) & (y >= 0) & (x < width) & (y < height)
        known[known] &= grid['free'][y[known], x[known]]
        distances = wall_distances(grid, pts, pose)
        conflicts = known & np.isfinite(distances) & (distances > .50)
        votes[bins[conflicts]] += 1
    repeated = votes >= 5
    # Contiguous runs of at least 9 degrees. Never omit isolated outliers.
    starts = repeated & np.roll(repeated,-1) & np.roll(repeated,-2)
    selected = starts | np.roll(starts,1) | np.roll(starts,2)
    return frozenset(np.flatnonzero(selected).tolist())


def structural_view(scan, geometry, excluded):
    """A temporary view of one scan for matching only. Never edit raw LiDAR."""
    if not excluded:
        return scan
    from map_matching import scan_points
    full, bins = scan_points(scan, geometry, with_bins=True)
    if not len(full) or sum(i in excluded for i in bins) * 4 > len(full):
        raise NeedsSeed('Too much of the live view differs from the saved floor')
    return dict(scan, points=[r for r in scan.get('points', [])
                              if int((r[0] % 360)//3) not in excluded])


def wall_scan(grid, scan, geometry, pose, *, require_clutter=False, dense=False):
    """Select by measured range alone, before binning. Leave sensor data intact."""
    from map_matching import scan_points
    if require_clutter:
        full = scan_points(scan, geometry)
        near = full[np.linalg.norm(full, axis=1) < 1.25]
        dist = wall_distances(grid, near, pose)
        # This fallback is for predominantly short returns where the saved
        # map has no nearby wall, never a generic retry on arbitrary failures.
        if np.count_nonzero(np.isfinite(dist) & (dist > .12)) < max(8, len(full)/3):
            raise NoNearClutter('Fresh scans do not confirm the saved walls')
    view = dict(scan, points=[r for r in scan.get('points', []) if r[1] >= 1.25])
    # For a verified changed sector, use the same angular resolution as
    # turn_cloud for support. The independent pose score still uses 3° bins.
    pts = scan_points(view, geometry, degrees_per_bin=.5 if dense else 3)
    hits = pts[wall_distances(grid, pts, pose) <= max(.12, 2*grid['res'])]
    angles = np.arctan2(hits[:,1], hits[:,0])
    groups = np.bincount(np.floor((angles % math.tau)/(math.pi/6)).astype(int), minlength=12)
    if (len(hits) < max(14, .80*len(pts)) or np.count_nonzero(groups >= 2) < 3 or
            np.count_nonzero(np.linalg.norm(hits, axis=1) >= 2.) < 5 or
            np.linalg.norm(np.ptp(hits, axis=0)) < 2.):
        raise NeedsSeed('Too few well-spaced distant wall hits')
    return view


def confirm_alignment(saved, seed, next_frame, *, fixed=False, dense=False):
    """Estimate from six fresh scans, then test six others at a fixed pose."""
    from map_matching import match_scan
    proposals, fits = [], []
    for _ in range(6):
        scan, geometry = next_frame()
        result = match_scan(saved, scan, geometry, seed=seed, degrees_per_bin=.5 if dense else 3)
        if dense and (result['rays'] < 60 or result['status']=='ambiguous' or
                      (result['status']=='matched' and not nearby(seed,result['pose'],.10,.08))):
            raise NeedsSeed('Dense scan did not uniquely support the aligned position')
        fits.append((result['status'], result.get('score'), result.get('rays')))
        if result['status'] == 'matched' and nearby(seed, result['pose'], .12, .12):
            x, y, yaw = result['pose']
            proposals.append([x, y, math.remainder(yaw-seed[2], math.tau)])
    if len(proposals) < 5 or np.ptp(proposals, axis=0).max() > .09:
        print('Map verification', len(proposals), 'of 6 poses near seed, fits', fits, flush=True)
        raise ScanDisagreement('Fresh scans disagree on the map position')
    x, y, delta = np.median(proposals, axis=0)
    pose = [float(x), float(y), math.remainder(seed[2]+delta, math.tau)]
    if fixed:
        # A narrow view may corroborate a whole-map fit but cannot steer it.
        if not nearby(seed, pose, .10, .08):
            raise NeedsSeed('Distant scans disagree with the full map')
        pose = seed
    scores = []
    for _ in range(6):
        scan, geometry = next_frame()
        result = match_scan(saved, scan, geometry, seed=pose, verify=True, degrees_per_bin=.5 if dense else 3)
        if result['status'] != 'matched' or (dense and result['rays'] < 60):
            print('Fixed LiDAR check failed', result, 'previous scores', scores, flush=True)
            raise ScanDisagreement('Fresh LiDAR could not confirm the aligned position')
        scores.append(result['score'])
    print('Map alignment confirmed', len(proposals), 'proposals, 6 checks, minimum score',
          min(scores), 'pose', pose, flush=True)
    return pose


@dataclass(frozen=True)
class DenseMatch:
    pose: list
    instance: str
    odometry: list
    finished: float


def dense_restore_support(grid, scan, geometry, candidate, reported):
    """Independent wall support at a slightly shifted, post-load SLAM pose.

    Only for dense matches with prior global agreement. Keep the frozen
    candidate test and verify the actual graph transform on the same rays.
    This never changes a pose or fits an offset to the verification data.
    """
    from map_matching import match_scan, scan_points
    if not nearby(candidate, reported, .04, .025):
        return False
    fixed = match_scan(grid, scan, geometry, seed=candidate, verify=True, degrees_per_bin=.5)
    if fixed['status'] != 'matched' or fixed['rays'] < 60:
        return False
    pts = scan_points(scan, geometry, degrees_per_bin=.5)
    dist = wall_distances(grid, pts, reported)
    # Count all independent rays, including misses. Require support across
    # the view inside half of the original 12 cm wall window.
    close = dist <= .06
    if (close.mean() < .60 or (dist <= .12).mean() < .72 or
            np.median(dist) > .04 or sectors(pts[close]) < 3):
        return False
    ox, oy, yaw = grid['origin']
    center = (np.asarray(reported[:2]) - [ox,oy]) @ rotation(-yaw)
    free = grid['free']
    h, w = free.shape
    x, y = np.floor(center/grid['res']).astype(int)
    if not (0 <= x < w and 0 <= y < h and free[y,x]):
        return False
    vectors = pts @ rotation(reported[2]-yaw)
    for fraction in (.35, .70):
        x,y = np.floor((center+vectors*fraction)/grid['res']).astype(int).T
        valid = (x>=0) & (x<w) & (y>=0) & (y<h)
        if np.count_nonzero(free[y[valid],x[valid]]) < .95*len(pts):
            return False
    return True


@dataclass(frozen=True)
class ParkedResume(DenseMatch):
    saved_pose: list


def parked_resume_support(grid, scan, geometry, saved_pose, reported):
    """Both fixed graph poses must independently pass native wall and free-space checks."""
    return (nearby(saved_pose, reported, .04, .05)
            and dense_restore_support(grid, scan, geometry, saved_pose, saved_pose)
            and dense_restore_support(grid, scan, geometry, reported, reported))


def confirm_dense(saved, seed, next_frame):
    """Require independent global agreement plus six held-out dense scans."""
    from map_matching import match_scan
    # Avoid overweighting a single flat wall. Require both spatial coverage
    # and unique global matches with no position hint or excluded sectors.
    poses = []
    def distributed_frame():
        from map_matching import scan_points
        scan, geometry = next_frame()
        points = scan_points(scan, geometry, degrees_per_bin=.5)
        if len(points) < 60 or sectors(points) < 3:
            raise NeedsSeed('Too few distributed LiDAR returns')
        return scan, geometry
    for _ in range(3):
        scan, geometry = distributed_frame()
        fit = match_scan(saved, scan, geometry, degrees_per_bin=.5)
        if fit['status'] == 'ambiguous':
            raise NarrowViewTie('Multiple positions fit the live map')
        if fit['status'] == 'matched':
            if seed is None:
                seed = fit['pose']
            if not nearby(seed, fit['pose'], .10, .08):
                raise NeedsSeed('Global LiDAR position disagrees with the aligned walls')
            if fit['margin'] >= .10:
                poses.append(fit['pose'])
    if len(poses) < 2:
        raise NarrowViewTie('Fresh scans disagree on the map position')
    pose = confirm_alignment(saved, seed, distributed_frame, dense=True)
    if not all(nearby(pose,p,.10,.08) for p in [seed,*poses]):
        raise NeedsSeed('Dense position disagrees with the global matches')
    print('Dense position confirmed by',len(poses),'global matches and 6 fresh scans',pose,flush=True)
    return pose


def confirm_walls(saved, live, origin, seed, next_frame, deadline, instance, odometry, *, training=()):
    """Re-solve the entire map without near features before using a partial view."""
    if ('turn_points' not in live and saved['distance'].shape == live['distance'].shape and
            np.array_equal(saved['distance'], live['distance'])):
        raise NeedsSeed('Cannot verify a map against itself')
    distant = align_grids(saved, live, origin, deadline, distant_only=True)
    if not nearby(seed, distant, .08, .055):
        raise NeedsSeed('Distant walls suggest another position')
    points = wall_points(live, origin)
    points = points[np.linalg.norm(points, axis=1) >= 2.]
    if not check_wall_pose(saved, points, seed):
        raise NeedsSeed('Distant walls disagree with the full map')

    def structural_frame():
        scan, geometry = next_frame()
        return wall_scan(saved, scan, geometry, seed, require_clutter=True), geometry

    excluded = frozenset()
    try:
        pose = confirm_alignment(saved, seed, structural_frame, fixed=True)
    except NoNearClutter:
        # Do not fit a mask to the held-out frames. Use only the first six
        # full scans from the original, failed attempt at this parked pose.
        if len(training) != 6:
            raise
        excluded = changed_sectors(saved, training, seed)
        if not excluded:
            raise
        print('Changed saved free space, checking fixed sectors', sorted(excluded), flush=True)
        from map_matching import match_scan
        def fresh_view():
            scan, geometry = next_frame()
            return structural_view(scan, geometry, excluded), geometry
        # Re-solve globally without seeding the fresh scans. A competing
        # confident solution invalidates the candidate, even if two agree.
        matches = 0
        for _ in range(3):
            scan, geometry = fresh_view()
            fit = match_scan(saved, scan, geometry)
            if fit['status'] == 'matched':
                if not nearby(seed, fit['pose'], .10, .08):
                    raise NeedsSeed('Fresh LiDAR suggests another map position')
                if fit['margin'] >= .10:
                    matches += 1
        print('Changed area global matches', matches, 'of 3', flush=True)
        if matches < 2:
            raise NarrowViewTie('Fresh scans could not distinguish the saved position')
        pose = confirm_alignment(saved, seed, fresh_view, fixed=True)
    return WallMatch(pose, instance, list(odometry), time.monotonic(), points, excluded)


@dataclass(frozen=True)
class SurroundMatch(DenseMatch):
    points: np.ndarray
    far: np.ndarray


def confirm_surround(saved, live, origin, seed, next_frame, deadline, instance, odometry):
    """Resolve a narrow-view tie using independently aligned surrounding walls."""
    from map_matching import match_scan, scan_points
    if ('turn_points' not in live and np.array_equal(saved['distance'],live['distance'])):
        raise NeedsSeed('Cannot align a map against itself')
    distant = align_grids(saved, live, origin, deadline, distant_only=True)
    pts = wall_points(live, origin)
    far = pts[np.linalg.norm(pts, axis=1)>=2.]
    def supported(p):
        return (nearby(p,seed,.08,.055) and nearby(p,distant,.08,.055)
                and check_wall_pose(saved,pts,p) and check_wall_pose(saved,far,p))
    if not supported(seed):
        raise NeedsSeed('Surrounding walls disagree')
    def fresh():
        scan, geometry = next_frame()
        rays = scan_points(scan, geometry, degrees_per_bin=.5)
        if len(rays)<60 or sectors(rays)<3 or time.monotonic()>=deadline:
            raise NeedsSeed('Need fresh distributed LiDAR for wall alignment')
        return scan, geometry
    # Separate the wide-angle location decision from the sub-cell refinement.
    # Even the best unseeded single-view peak must fall in this map basin.
    for _ in range(3):
        scan, geometry = fresh()
        fit = match_scan(saved,scan,geometry,degrees_per_bin=.5,include_peak=True)
        if fit['score']<.60 or not nearby(seed,fit.get('peak'),.14,.08):
            raise NeedsSeed('Fresh LiDAR contradicts the surrounding walls')
    samples = [fresh() for _ in range(6)]
    candidates = [seed]
    # A partial view may slide along a long wall. Where the free XY fit
    # disagrees, keep the full-grid translation and refine only yaw.
    turns = [[*seed[:2], math.remainder(seed[2]+k*.01,math.tau)] for k in range(-5,6)]
    turns = [p for p in turns if supported(p)]
    for scan,geometry in samples:
        fit = match_scan(saved,scan,geometry,seed=seed,degrees_per_bin=.5,include_peak=True)
        if fit['score']>=.60 and supported(fit.get('peak')):
            candidates.append(fit['peak'])
        elif turns:
            scored = [(match_scan(saved,scan,geometry,seed=p,verify=True,degrees_per_bin=.5),p)
                      for p in turns]
            best,p = max(scored,key=lambda row:row[0]['score'])
            if best['status']=='matched':
                candidates.append(p)
    if len(candidates)<4:
        raise NeedsSeed('Too few poses agree with the surrounding walls')
    def quality(p):
        return min(match_scan(saved,s,g,seed=p,verify=True,degrees_per_bin=.5)['score']
                   for s,g in samples)
    pose = max(candidates,key=quality)
    # Held-out measurements, no refinement or sector masking here.
    scores = []
    for _ in range(6):
        scan, geometry = fresh()
        fit = match_scan(saved,scan,geometry,seed=pose,verify=True,degrees_per_bin=.5)
        if fit['status']!='matched':
            raise NeedsSeed('Fresh LiDAR did not verify the fixed position')
        scores.append(fit['score'])
    print('Surrounding walls and 6 fixed scans verified',pose,'min',min(scores),flush=True)
    return SurroundMatch(pose,instance,list(odometry),time.monotonic(),pts,far)
