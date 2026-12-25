"""Pick a promising nearby heading from a completed turn. No motion or pose acceptance."""
import math
import time

import numpy as np

from map_alignment import align_grids, check_wall_pose, turn_cloud, wall_scan
from map_library import NeedsSeed, nearby
from map_matching import match_scan


def choose_view(saved, views, geometry, deadline):
    """Return a relative yaw and predicted pose at the search origin, in radians.

    Both are hints. The caller must independently verify fresh scans at the
    destination before restoring the saved map.
    """
    def check_time():
        if not time.monotonic() < deadline:
            raise NeedsSeed('View search timed out')

    check_time()
    if (not views or len(views) != 9 or
            any(not math.isfinite(yaw) or
                abs(math.remainder(yaw-views[0][0]-i*math.pi/4, math.tau)) > .12
                for i, (yaw, _) in enumerate(views))):
        raise NeedsSeed('Incomplete 360° view')
    live = turn_cloud(views, geometry)
    origin = [0., 0., 0.]
    start = align_grids(saved, live, origin, deadline)
    distant = align_grids(saved, live, origin, deadline, distant_only=True)
    points = live['turn_points']
    far = points[np.linalg.norm(points, axis=1) >= 2.]
    if not nearby(start, distant, .08, .055) or not check_wall_pose(saved, far, start):
        raise NeedsSeed('Distant walls disagree with the turn')

    choices, exploratory = [], []
    limit = math.pi/2
    # The first and last frames both face the heading that failed.
    for yaw, scan in views[1:-1]:
        check_time()
        angle = math.remainder(yaw-views[-1][0], math.tau)
        if abs(angle) > limit + .02:
            continue
        pose = [*start[:2], math.remainder(start[2]+angle, math.tau)]
        fixed = match_scan(saved, scan, geometry, seed=pose, verify=True)
        if fixed['status'] != 'matched':
            # A prediction only chooses which way to look. A single historical
            # frame need not establish the final pose to justify a fresh view.
            # A confident contradictory global pose rules that direction out.
            if fixed['score'] >= .50 and fixed['rays'] >= 20:
                hint = match_scan(saved, scan, geometry)
                if (hint['status'] != 'ambiguous' and
                        (hint['status'] != 'matched' or nearby(pose, hint['pose'], .10, .08))):
                    exploratory.append((fixed['score'], -abs(angle), angle))
            try:
                scan = wall_scan(saved, scan, geometry, pose, require_clutter=True)
            except NeedsSeed:
                continue
            fixed = match_scan(saved, scan, geometry, seed=pose, verify=True)
            if fixed['status'] != 'matched':
                continue
        check_time()
        global_fit = match_scan(saved, scan, geometry)
        if (global_fit['status'] != 'matched' or
                not nearby(pose, global_fit['pose'], .10, .08)):
            continue
        # Prefer strong support at the predicted and independently solved
        # transforms, then uniqueness and shorter angular travel.
        choices.append((min(fixed['score'], global_fit['score']),
                        global_fit['margin'], -abs(angle), angle))
    check_time()
    if not choices and exploratory:
        print('Fresh view needed at suggested angle', math.degrees(max(exploratory)[-1]), flush=True)
        return max(-limit, min(limit, max(exploratory)[-1])), start
    if not choices:
        raise NeedsSeed('No reliable nearby view from this turn')
    return max(-limit, min(limit, max(choices)[-1])), start
