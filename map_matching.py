"""Match a stopped robot's masked LiDAR returns against an immutable saved grid."""
import base64
import io
import math

import numpy as np
from PIL import Image
from scipy.ndimage import distance_transform_edt


def decode_map(tile):
    width, height = tile['width'], tile['height']
    if not (type(width) is int and type(height) is int and 0 < width <= 4096 and
            0 < height <= 4096 and width * height <= 12_582_912 and .0099 <= tile['resolution'] <= .2):
        raise ValueError('Invalid saved map geometry')
    with Image.open(io.BytesIO(base64.b64decode(tile['png'], validate=True))) as image:
        if image.size != (width, height):
            raise ValueError('Saved grid dimensions disagree with image')
        # Palette indices can be remapped during PNG compression. Decode the
        # display palette and flip from image coordinates to world coordinates.
        red = np.asarray(image.convert('RGB'))[::-1, :, 0]
    occupied = (red >= 39) & (red <= 87)
    free = red >= 143
    if occupied.sum() < 10 or not free.any():
        raise ValueError('Saved map has too little known space')
    return free, occupied


def prepare_map(tile):
    free, occupied = decode_map(tile)
    distances = distance_transform_edt(~occupied).astype(np.float32) * tile['resolution']
    return {'free': free, 'distance': distances, 'origin': tile['origin'], 'res': tile['resolution']}


def scan_points(lidar, geometry, *, degrees_per_bin=3, with_bins=False, max_range=6.):
    mount = geometry['lidar']
    bins = {}
    edges = list(zip(geometry['footprint'], geometry['footprint'][1:] + geometry['footprint'][:1]))
    for degrees, meters, quality in lidar.get('points', []):
        if not (.12 <= meters <= max_range and math.isfinite(degrees) and quality > 0):
            continue
        degrees %= 360
        if any(a <= degrees <= b for a, b in mount['wheel_masks_deg']):
            continue
        bearing = math.radians(mount['yaw_deg'] - degrees)
        x = mount['x'] + meters * math.cos(bearing)
        y = mount['y'] + meters * math.sin(bearing)
        if all((bx-ax)*(y-ay) - (by-ay)*(x-ax) <= 0 for (ax, ay), (bx, by) in edges):
            continue
        # Equal angular weight stops one highly sampled wall from dominating.
        index = int(degrees // degrees_per_bin)
        if index not in bins or meters < bins[index][0]:
            bins[index] = (meters, x, y)
    indices = sorted(bins)
    points = np.asarray([bins[i][1:] for i in indices], dtype=float).reshape(-1, 2)
    return (points, np.asarray(indices, dtype=int)) if with_bins else points


def match_scan(grid, lidar, geometry, seed=None, verify=False, *, degrees_per_bin=3, include_peak=False):
    """Find distinct basins globally, near a user seed, or verify a fixed pose."""
    if seed is not None and (len(seed) != 3 or not all(math.isfinite(v) for v in seed)):
        raise ValueError('Invalid map pose')
    if verify and seed is None:
        raise ValueError('Verification needs a map pose')
    points = scan_points(lidar, geometry, degrees_per_bin=degrees_per_bin)
    result = {'status': 'insufficient', 'reason': 'Too few independent LiDAR returns',
              'pose': None, 'score': 0., 'rays': len(points)}
    if len(points) < 14 or np.linalg.norm(np.ptp(points, axis=0)) < .55:
        return result
    dist, free, res = grid['distance'], grid['free'], grid['res']
    height, width = free.shape
    ox, oy, oyaw = grid['origin']
    ca, sa = math.cos(oyaw), math.sin(oyaw)
    if seed is not None:
        dx, dy = seed[0]-ox, seed[1]-oy
        seed = ((ca*dx+sa*dy)/res, (-sa*dx+ca*dy)/res, seed[2]-oyaw)

    def score(x, y, heading, rays, tolerance):
        # All x/y here are continuous grid corner coordinates in cell units.
        cs, sn = math.cos(heading), math.sin(heading)
        ex = (cs*rays[:, 0]-sn*rays[:, 1])/res
        ey = (sn*rays[:, 0]+cs*rays[:, 1])/res
        def cells(fraction):
            xx = x[:, None] + fraction*ex
            yy = y[:, None] + fraction*ey
            ok = (xx >= 0) & (xx < width) & (yy >= 0) & (yy < height)
            return yy.astype(int).clip(0,height-1), xx.astype(int).clip(0,width-1), ok
        iy, ix, inside = cells(1.)
        hit = (np.maximum(0., 1.-dist[iy, ix]/tolerance)*inside).mean(axis=1)
        clear = np.zeros_like(hit)
        for fraction in (.35, .70):
            iy, ix, inside = cells(fraction)
            clear += (free[iy, ix]*inside).mean(axis=1)*.5
        ix, iy = x.astype(int).clip(0,width-1), y.astype(int).clip(0,height-1)
        valid = (x >= 0) & (x < width) & (y >= 0) & (y < height) & free[iy, ix]
        return hit*(.72+.28*clear)*valid

    def world(x,y,h):
        return [float(ox + res*(ca*x-sa*y)), float(oy + res*(sa*x+ca*y)), math.remainder(oyaw+h, math.tau)]

    def collect(x, y, angles, rays, tolerance, count):
        out = []
        for h in angles:
            values = score(x,y,h,rays,tolerance)
            for i in np.argsort(values)[-count:]:
                out.append((float(values[i]), x[i], y[i], h))
        return sorted(out, reverse=True)

    def separated(a, b, meters, radians):
        return math.hypot(a[1]-b[1], a[2]-b[2])*res > meters or abs(math.remainder(a[3]-b[3],math.tau)) > radians

    def diverse(items, limit, meters, radians):
        out = []
        for row in items:
            if all(separated(row, prior, meters, radians) for prior in out):
                out.append(row)
                if len(out) == limit:
                    break
        return out

    def lattice(cx, cy, extent, spacing):
        offsets = np.arange(-extent, extent+spacing/2, spacing)/res
        xx, yy = np.meshgrid(cx+offsets, cy+offsets)
        return xx.ravel(), yy.ravel()

    tol = max(.12, 2*res)
    if verify:
        x,y,h = seed
        best = float(score(np.array([x]),np.array([y]),h,points,tol)[0])
        result.update(score=round(best,3), reason='LiDAR does not fit the saved walls')
        if best >= .60:
            result.update(status='matched',pose=world(x,y,h),reason='LiDAR agrees with the reported map pose')
        return result
    if seed is None:
        step = max(1, round(max(.14, max(width,height)*res/80)/res))
        ys, xs = np.nonzero(free[::step, ::step])
        x, y = xs*step+.5, ys*step+.5
        angles = np.arange(-math.pi,math.pi,math.pi/24)
        tol_coarse = max(.35, step*res*2)
    else:
        x,y = lattice(seed[0],seed[1],.32,.08)
        angles = seed[2]+np.radians(np.arange(-20,21,4))
        tol_coarse = .23
    if not len(x):
        return result
    coarse = collect(x,y,angles,points[::max(1,len(points)//26)],tol_coarse,30)
    basins = diverse(coarse, 18, .25, math.radians(18))
    middle = []
    for _,cx,cy,h in basins:
        x,y = lattice(cx,cy,.18,.06)
        middle += collect(x,y,h+np.radians(np.arange(-8,9,2)),points,.19,2)
    fine = []
    for _,cx,cy,h in diverse(sorted(middle,reverse=True), 12,.15,math.radians(10)):
        x,y = lattice(cx,cy,.06,.02)
        fine += collect(x,y,h+np.radians(np.arange(-3,4)),points,tol,1)
    ranked = sorted(fine, reverse=True)
    best = ranked[0]
    rival = next((r for r in ranked if separated(best,r,.26,math.radians(15))), None)
    margin = best[0]-(rival[0] if rival else 0.)
    result.update(score=round(best[0],3), margin=round(margin,3))
    # Diagnostic only. An ambiguous peak is never returned as an accepted pose.
    if include_peak:
        result['peak'] = world(*best[1:])
    if best[0] < .60:
        result['reason'] = 'Live scan does not fit enough saved walls'
    elif margin < .075:
        result.update(status='ambiguous', reason='Multiple positions match the scan')
    else:
        result.update(status='matched', pose=world(*best[1:]), reason='LiDAR matched the saved map')
    return result


def sweep_support(grid, evidence, lidar, geometry, pose):
    """Test a known full-sweep solution against a fresh partial field of view."""
    points = scan_points(lidar, geometry)
    final = scan_points(evidence.final_scan, geometry)
    if min(len(points), len(final)) < 15:
        return False, 'too few independent returns'

    # Require overlap in both directions. A smaller subset or a changed scene
    # must not validate a cached panorama just because the robot stayed parked.
    delta = points[:, None, :] - final[None, :, :]
    shared = (delta * delta).sum(axis=2) <= .10 ** 2
    if min(shared.any(axis=0).mean(), shared.any(axis=1).mean()) < .70:
        return False, 'scene changed since the turn'

    # Keep the original global score and uniqueness checks. Recheck its full
    # field of view at the proposed (or actually restored) map transform.
    full = match_scan(grid, evidence.panorama, evidence.geometry, seed=pose, verify=True)
    if full['status'] != 'matched':
        return False, 'panorama disagrees with transform (score %.3f)' % full['score']

    # Independently require fresh, distributed wall hits at that same transform.
    # Distances use the matcher’s existing 12 cm endpoint tolerance.
    x, y, yaw = pose
    ox, oy, rotation = grid['origin']
    c, s = math.cos(yaw - rotation), math.sin(yaw - rotation)
    dx, dy = x - ox, y - oy
    offset = [dx*math.cos(rotation) + dy*math.sin(rotation),
              dy*math.cos(rotation) - dx*math.sin(rotation)]
    cells = np.floor((points @ np.array([[c,s],[-s,c]]) + offset) / grid['res']).astype(int)
    ix, iy = cells.T
    h, w = grid['distance'].shape
    inside = (ix >= 0) & (ix < w) & (iy >= 0) & (iy < h)
    hit = inside & (grid['distance'][iy.clip(0,h-1), ix.clip(0,w-1)] <= max(.12, 2*grid['res']))
    sectors = np.floor(np.arctan2(points[hit,1], points[hit,0]) / (math.pi/4)).astype(int) % 8
    spread = np.count_nonzero(np.bincount(sectors, minlength=8) >= 2)
    ok = hit.sum() >= 15 and hit.mean() >= .60 and spread >= 3
    return bool(ok), 'panorama %.3f, live hits %d/%d across %d sectors' % (
        full['score'], hit.sum(), len(points), spread)
