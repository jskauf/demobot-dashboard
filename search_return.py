"""Bounded second viewpoint for a failed saved-map scan. No route commands."""
from dataclasses import dataclass
import math
import time

import numpy as np

from map_alignment import check_wall_pose, rotation, turn_cloud, wall_distances
from map_library import AlignmentInvalidated, NeedsSeed, nearby
from map_matching import scan_points
from map_search import choose_view


def same_scene(reference, current, layout):
    a, b = scan_points(reference, layout), scan_points(current, layout)
    if min(len(a), len(b)) < 15:
        return False
    common = np.sum((a[:, None, :]-b[None, :, :])**2, axis=2) <= .10**2
    return min(common.any(axis=0).mean(), common.any(axis=1).mean()) >= .70


@dataclass(frozen=True)
class SearchPlan:
    identity: str
    instance: str
    start: object
    delta: float
    expected: list
    walls: np.ndarray
    completed: object = None

    @classmethod
    def propose(cls, library, saved, completed):
        geometry = library.snapshot()[3]
        delta, expected = choose_view(saved, completed.views, geometry, time.monotonic()+12)
        points = turn_cloud(completed.views, geometry)['turn_points']
        return cls(library.selected_id, library.instance, completed.end, delta, expected,
                   points[np.linalg.norm(points, axis=1) >= 2.], completed)

    def current(self, library, identity):
        return (identity == self.identity == library.selected_id and
                self.instance and self.instance == library.instance and
                0 <= time.monotonic()-self.start.finished < (17 if library.recovery.exists() else 120) and
                library.unverified and not library.active_id and
                (not library.recovery.exists() or self.completed is not None))

    def locate(self, library, saved):
        if not self.current(library, library.operation['id']):
            raise NeedsSeed('Search expired. Take a fresh scan.')
        _, _, scan, geometry = library.fresh_scan(after=time.time()*1000)
        if not same_scene(self.start.scan, scan, geometry):
            raise NeedsSeed('The view changed. Take a fresh scan.')
        _, _, end = library.sweep.search_turn(self.delta, self.start, 'Searching')
        if (end.epoch != self.start.epoch or not nearby(self.start.odom, end.odom, .035, math.pi) or
                abs(end.yaw-self.start.yaw-self.delta) > .04):
            raise AlignmentInvalidated('Search stopped outside the expected view')
        library.operation_update(message='Checking position from the new angle…')
        # Let the last local grid update arrive. Re-solve the independent live
        # grid with new frames. Never treat the view-selection hint as a pose.
        time.sleep(.9)
        def check_view():
            library.sweep.check()
            if (self.instance != library.instance or not 0 <= time.monotonic()-end.finished < 30
                    or library.selected_id != self.identity or library.operation['id'] != self.identity):
                raise AlignmentInvalidated('Search position expired')

        check_view()
        recovering = library.recovery.exists()
        try:
            if recovering:
                candidate, evidence = library.localize_grid(saved, self.instance, self.completed, viewpoint=end)
            else:
                candidate, evidence = library.localize_grid(saved, self.instance)
        except AlignmentInvalidated:
            raise
        except NeedsSeed as error:
            # A grid can be ambiguous even when this stationary view is
            # globally unique. Do not seed the fresh solve with the hint.
            check_view()
            if recovering or library.recovery.exists() or library.active_id or not library.unverified:
                raise
            print('Search grid inconclusive, checking parked LiDAR:', error, flush=True)
            library.operation_update(message='Checking full-resolution LiDAR at the new angle…')
            try:
                candidate, evidence = library.parked_dense(saved, self.instance, True, viewpoint=end)
            except AlignmentInvalidated:
                raise
            except NeedsSeed as error:
                check_view()
                print('Search dense match inconclusive, checking global LiDAR:', error, flush=True)
                library.operation_update(message='Checking independent LiDAR scans…')
                candidate, evidence = library.parked_global(saved, self.instance, end)
        expected = [*self.expected[:2], self.expected[2]+end.yaw-self.start.yaw]
        if not nearby(expected, candidate, .10, .08):
            raise NeedsSeed('Search disagrees with the original scan')
        check_view()
        return candidate, evidence, end

    def verify_parked(self, library, end):
        _, packet, scan, _ = library.fresh_scan(after=time.time()*1000)
        library.sweep.check()
        if (library.instance != self.instance or not 0 <= time.monotonic()-end.finished < 35
                or not packet.get('wheels_online') or not nearby(end.odom,packet.get('odom_pose'),.03,.04)
                or abs(scan['stamp']*1000-(packet.get('odom_stamp_ms') or 0))>750):
            raise AlignmentInvalidated('Search position changed before restore')

    def return_to_start(self, library, saved, candidate, end):
        # Only after ordinary pre- AND post-restore checks. While loading, every
        # other motion source stays blocked and the browser must keep its lease.
        library.sweep.check()
        if library.instance != self.instance or time.monotonic()-end.finished > 45:
            raise NeedsSeed('Return expired. Check position.')
        _, packet, _, _ = library.fresh_scan(after=time.time()*1000)
        if not nearby(candidate, packet.get('pose'), .10, .09):
            raise NeedsSeed('Position changed before return')
        library.operation_update(message='Position verified · returning to starting heading…')
        reverse = self.start.yaw-end.yaw
        _, _, back = library.sweep.search_turn(max(-math.pi/2, min(math.pi/2, reverse)),
                                                end, 'Returning')
        library.sweep.cancel()
        if (abs(back.yaw-self.start.yaw) > .04 or
                not nearby(self.start.odom, back.odom, .04, .05)):
            raise NeedsSeed('Check starting heading')
        library.operation_update(message='Checking the starting view…')
        time.sleep(.6)
        delta = back.yaw-self.start.yaw
        expected = [*self.expected[:2], self.expected[2]+delta]
        by_gyro = [*candidate[:2], candidate[2]+back.yaw-end.yaw]
        points = self.walls @ rotation(-delta)
        after = stamp = time.time()*1000
        previous, good = None, 0
        while time.time()*1000-after < 4500:
            tile, packet, scan, geometry = library.fresh_scan(previous, stamp)
            previous, stamp = scan['id'], scan['stamp']*1000
            if (library.instance != self.instance or not packet.get('wheels_online') or
                    not nearby(back.odom, packet.get('odom_pose'), .03, .04)):
                raise NeedsSeed('Odometry changed on return')
            pose = packet.get('pose')
            if (not tile or any((packet.get(k) or 0) <= after or abs(stamp-packet[k]) > 750
                    for k in ('pose_stamp_ms','pose_received_ms','map_odom_stamp_ms','odom_stamp_ms')) or
                    not nearby(expected, pose, .10, .09) or not nearby(by_gyro, pose, .10, .09) or
                    not check_wall_pose(saved, points, pose) or
                    not same_scene(self.start.scan, scan, geometry)):
                good = 0
                continue
            # After the verified load, monitor the same distant wall features
            # across the short return, including live support across sectors.
            # Use the same resolution as the turn cloud. A nearer return can
            # otherwise erase a distant wall in the same 3-degree bin.
            live, bins = scan_points(scan, geometry, degrees_per_bin=.5, with_bins=True)
            far = np.linalg.norm(live, axis=1) >= 1.25
            live, bins = live[far], bins[far]
            supported = wall_distances(saved, live, pose) <= max(.12, 2*saved['res'])
            hits = live[supported]
            # Keep the original angular coverage requirement, even for a
            # densely sampled patch of wall.
            independent = np.unique(bins[supported] // 6).size
            sectors = np.floor(np.arctan2(hits[:,1], hits[:,0])/(math.pi/4)).astype(int) % 8
            spread = np.count_nonzero(np.bincount(sectors, minlength=8) >= 2)
            good = good+1 if independent >= 15 and len(hits) >= .60*len(live) and spread >= 3 else 0
            if good >= 3:
                print('Search return verified', pose, 'gyro error deg', math.degrees(delta), flush=True)
                return
        raise NeedsSeed('Returned · position needs a fresh check')
