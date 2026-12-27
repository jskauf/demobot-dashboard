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
