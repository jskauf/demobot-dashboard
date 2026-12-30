"""Compare two fixed poses on a single, independent LiDAR sweep.

The caller owns the map epoch, scan freshness, odometry transport and voting
across distinct sweeps. All grids here are precomputed, immutable snapshots.
This module never searches for a third pose or reads the live obstacle layer.
"""

import numpy as np
from scipy.spatial import cKDTree

from map_alignment import sectors
from map_library import valid_pose
from map_matching import decode_map, scan_points
from wall_check import ray_evidence, summarize


def prepare_preview(tile):
    """Index wall cells once. Only evaluate distances next to actual endpoints."""
    free, occupied = decode_map(tile)
    # The zero mask also lets ray_evidence distinguish occupied and unknown.
    return dict(free=free, distance=~occupied, origin=tile['origin'], res=tile['resolution'],
                wall_index=cKDTree(np.argwhere(occupied)[:, ::-1]))


def _comparison(grid, points, proposed, previous, source):
    known, hits, dist = ray_evidence(grid, points, proposed)
    old_known, old_hits, old_dist = ray_evidence(grid, points, previous)
    current = summarize(points, known, hits, dist)
    old = summarize(points, old_known, old_hits, old_dist)
    # Score the SAME rays in both frames. A pose that drops contradictory
    # points into unknown map space cannot win by shrinking its denominator.
    common = known & old_known
    n = int(common.sum())
    improvement = np.fmax(0., 1. - dist / .12) - np.fmax(0., 1. - old_dist / .12)
    gain = float(improvement.mean())
    paired = float(improvement[common].mean()) if n else 0.
    # An older, trusted map with sparse conflicting evidence still vetoes
    # a newer snapshot. Mirror FloorExtension's partial-coverage safeguard.
    conflict = (current['known'] >= 12 and current['support'] < .45) or (
        old['state'] == 'agree' and (current['state'] != 'agree' or gain < -.05))
    # Require broad positive evidence, not a cluster on one changed object.
    ok = (current['state'] == 'agree' and current['median'] <= .075
          and n >= 35 and paired >= .06 and gain >= .08
          and sectors(points[hits]) >= 3 and sectors(points[common & (improvement > .05)]) >= 2)
    return dict(ok=bool(ok), source=source, previousSupport=old['support'],
                previousMedian=old['median'], gain=gain, pairedRays=n,
                reason='supported' if ok else 'conflict' if conflict else 'inconclusive',
                **current)


def vote(reference, extension, preview, frame, before_pose):
    """Check a proposed correction at the scan midpoint, in priority order."""
    result = dict(ok=False, source=None, state='unknown', rays=0, known=0, hits=0,
                  sectors=0, support=None, previousSupport=None, median=None,
                  previousMedian=None, gain=None, pairedRays=0, reason='insufficient')
    if not frame or not valid_pose(frame.pose) or not valid_pose(before_pose) or not frame.scan:
        return result
    points = scan_points(frame.scan, frame.geometry, degrees_per_bin=.5)
    result['rays'] = len(points)
    if len(points) < 60:
        return result

    for source, grid in (('reference', reference), ('saved-extension', extension),
                         ('saved-preview', preview)):
        if grid is None:
            continue
        check = _comparison(grid, points, frame.pose, before_pose, source)
        # Never select a newer revision to circumvent a trusted disagreement
        # or an already supported but indistinguishable pair of poses.
        if (check['ok'] or check['reason'] == 'conflict' or check['state'] == 'agree'
                or (source == 'reference' and check['state'] != 'unknown')):
            return check
        if check['known'] >= result['known']:
            result = check
    return result
