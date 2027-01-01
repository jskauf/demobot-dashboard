"""Single-scan wall agreement at a reported pose, using a prepared saved map."""
import numpy as np

from map_alignment import rotation, sectors, wall_distances
from map_library import valid_pose
from map_matching import scan_points


def wall_check(grid, scan, geometry, pose):
    """Measure the supplied pose without fitting or altering the map.

    The caller owns the immutable reference, scan timing and persistence of
    warnings. Results describe this frame only and never authorize motion.
    """
    result = dict(state='unknown', rays=0, known=0, hits=0, sectors=0,
                  support=None, median=None)
    if grid is None or not scan or not valid_pose(pose):
        return result
    points = scan_points(scan, geometry, degrees_per_bin=.5)
    result['rays'] = len(points)
    if not len(points):
        return result

    return summarize(points, *ray_evidence(grid, points, pose))


def foreground_evidence(grid, scan, geometry, pose, history):
    """Compare only repeated, stationary sight lines with their former range.

    A closer return remains a collision obstacle. This independent check can
    explain missing wall evidence, never verify a pose or clear a drift hold.
    """
    mount = geometry['lidar']
    origin = np.array([mount['x'], mount['y']])

    def ranges(frame):
        pts, bins = scan_points(frame, geometry, degrees_per_bin=1., with_bins=True)
        out = np.full(360, np.nan)
        out[bins] = np.linalg.norm(pts-origin, axis=1)
        return out

    # Require consistent background in two prior sweeps. No interpolating
    # across masked beams, unknown ranges, or missing measurements.
    a, b = (ranges(old) for old in history)
    far = np.minimum(a, b)
    far[np.abs(a-b) > .12] = np.nan
    points, bins = scan_points(scan, geometry, degrees_per_bin=.5, with_bins=True)
    if not len(points):
        return None
    known, hit, dist = ray_evidence(grid, points, pose)
    now = np.linalg.norm(points-origin, axis=1)
    shorter = known & ~hit & (now <= 1.5) & (far[bins//2]-now >= .35)
    # Scattered solitary misses are not a moving foreground. Require a
    # contiguous angular cluster and retain every agreeing endpoint.
    mask = np.zeros(360, dtype=bool)
    mask[bins[shorter]//2] = True
    cluster = mask & (np.roll(mask, 1) | np.roll(mask, -1))
    hidden = shorter & cluster[bins//2]
    if hidden.sum() < 6:
        return None
    visible = summarize(points, known & ~hidden, hit, dist)
    return dict(occluded=int(hidden.sum()), visible_support=visible['support'],
                visible_known=visible['known'], visible_sectors=visible['sectors'],
                visible_state=visible['state'], matching_sectors=int(sectors(points[hit])))


def ray_evidence(grid, points, pose):
    """Return known, agreeing, and distance arrays in input ray order."""
    # Work per ray, never over the full map. A wall may fall just across a
    # free/unknown boundary, so count positive wall matches on either side.
    # Misses in unexplored space supply no evidence of disagreement.
    distance = wall_distances(grid, points, pose)
    ox, oy, heading = grid['origin']
    center = (np.asarray(pose[:2]) - [ox, oy]) @ rotation(-heading)
    xy = points @ rotation(pose[2] - heading) + center
    x, y = np.floor(xy / grid['res']).astype(int).T
    height, width = grid['free'].shape
    inside = ((x >= 0) & (x < width) & (y >= 0) & (y < height)
              & np.isfinite(distance))
    hit = inside & (distance <= .12)
    known = hit.copy()
    known[inside] |= (grid['free'][y[inside], x[inside]]
                      | (grid['distance'][y[inside], x[inside]] == 0))
    return known, hit, distance


def summarize(points, known, hit, distance):
    result = dict(state='unknown', rays=len(points), known=0, hits=0, sectors=0,
                  support=None, median=None)
    count = int(known.sum())
    if not count:
        return result
    hits = int(hit.sum())
    coverage = int(sectors(points[known]))
    support = hits / count
    median = float(np.median(distance[known]))
    result.update(known=count, hits=hits, sectors=coverage,
                  support=support, median=median)
    if count < 60 or coverage < 3:
        return result
    if support < .45 and median > .15:
        result['state'] = 'disagree'
    elif support >= .65:
        result['state'] = 'agree'
    else:
        result['state'] = 'uncertain'
    return result
