"""Recent positive LiDAR evidence for the working floor, in map coordinates.

The serialized pose graph remains independent. Only measured endpoints and
occupied pixels traversed by multiple clear rays can change here. A blind
sector, an expired live dot or a missing frame makes no occupancy assertion.
"""

from collections import deque
from dataclasses import dataclass
import math

import numpy as np

from map_matching import scan_points


@dataclass(frozen=True)
class Policy:
    # One vote per revolution, independent of point density or dashboard rate.
    confirm_s: float = 1.0
    min_sweeps: int = 5
    max_gap_s: float = 0.35
    surface_m: float = 0.04  # shared live obstacle cell
    end_margin_m: float = 0.08  # shared range deadband
    max_spacing_deg: float = 2.0  # never infer open space from sparse beams
    endpoint_m: float = 6.0  # same local horizon as matching and SLAM
    sensor_m: float = 12.0  # valid measured returns accepted by the reader
    direct_sweeps: int = 3
    direct_gap_s: float = .18


def rotation(yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, s], [-s, c]])


def pixels(grid, xy):
    local = (xy - grid["origin"][:2]) @ rotation(-grid["origin"][2])
    x, y = np.floor(local / grid["resolution"]).astype(np.int64).T
    w, h = grid["width"], grid["height"]
    inside = (x >= 0) & (x < w) & (y >= 0) & (y < h)
    return y[inside] * w + x[inside], inside


def centers(grid, flat):
    w = grid["width"]
    xy = np.column_stack((flat % w, flat // w)) + 0.5
    return xy * grid["resolution"] @ rotation(grid["origin"][2]) + grid["origin"][:2]


class Edits:
    """Immutable snapshot, portable across ROS grid growth and origin shifts."""

    def __init__(self, hit=(), clear=()):
        self.hit, self.clear = (np.array(p, dtype=float).reshape(-1, 2) for p in (hit, clear))
        for a in (self.hit, self.clear):
            if not np.isfinite(a).all():
                raise ValueError("Invalid floor coordinates")
            a.flags.writeable = False

    def dump(self):
        return dict(version=1, hit=self.hit.tolist(), clear=self.clear.tolist())

    @classmethod
    def load(cls, data):
        if data.get("version") != 1:
            raise ValueError("Unsupported floor revision")
        return cls(data["hit"], data["clear"])

    def apply(self, grid):
        raw = grid["raw_cells"]
        if not len(self.clear) and not len(self.hit):
            return raw
        data = np.frombuffer(raw, dtype=np.uint8).copy()
        remove, _ = pixels(grid, self.clear)
        # Never manufacture explored floor out of unknown space.
        data[remove[(data[remove] >= 66) & (data[remove] <= 100)]] = 0
        add, _ = pixels(grid, self.hit)
        data[add] = 100
        return data.tobytes()


class Evidence:
    """Single writer. Only the latest brief voting window can alter a cell."""

    def __init__(self, edits, policy=Policy()):
        self.policy = policy
        self.hit = set(map(tuple, edits.hit.tolist()))
        self.clear = set(map(tuple, edits.clear.tolist()))
        self.last = None
        self.grid = None
        self.base = None
        self.geometry = None
        self.reset_votes()
        self.dirty = False

    def reset_votes(self):
        self.positive = {}
        self.negative = {}
        self.crossings = {}
        self.direct = {}

    def freeze(self):
        return Edits(list(self.hit), list(self.clear))

    def index(self, grid):
        # Re-index world samples only when the source grid or the edits change.
        self.grid = grid
        self.pitch = max(grid["resolution"], self.policy.surface_m)
        data = np.frombuffer(grid["raw_cells"], dtype=np.uint8)
        self.raw = data
        geometry = (grid["width"], grid["height"], grid["resolution"], tuple(grid["origin"]))
        if self.geometry != geometry:
            # The world-to-pixel mapping survives a fresh set of raw cells.
            # Reproject accumulated edits only if the grid geometry changes.
            self.added, self.removed, self.hit_bins = {}, {}, {}
            for points, table in ((self.hit, self.added), (self.clear, self.removed)):
                if points:
                    ordered = list(points)
                    xy = np.array(ordered)
                    idx, inside = pixels(grid, xy)
                    for i, j in zip(idx.tolist(), np.flatnonzero(inside).tolist()):
                        table.setdefault(i, set()).add(ordered[j])
                    if points is self.hit:
                        self.hit_bins = dict(zip(ordered, self.bin_ids(xy).tolist()))
            self.geometry = geometry
        if self.base is not grid:
            self.base = grid
            self.original = np.flatnonzero((data >= 66) & (data <= 100))
            self.original_xy = centers(grid, self.original)
            # Sort the immutable base only once per revision. Keep each pixel's
            # slot so removing one wall need not empty a shared bin.
            keys = self.bin_ids(self.original_xy)
            self.order = np.argsort(keys)
            self.sorted_bins = keys[self.order]
        keep = np.ones(len(self.original), dtype=bool)
        if self.removed:
            removed = np.fromiter(self.removed, dtype=np.int64)
            ix = np.searchsorted(self.original, removed)
            valid = ix < len(keep)
            ix = ix[valid]
            keep[ix[self.original[ix] == removed[valid]]] = False
        extra = np.fromiter(self.added, dtype=np.int64)
        extra_xy = centers(grid, extra)
        self.occupied = np.concatenate((self.original, extra))
        self.xy = np.vstack((self.original_xy, extra_xy))
        self.active = np.concatenate((keep, np.ones(len(extra), dtype=bool)))
        self.present = self.sorted_bins[keep[self.order]] if self.removed else self.sorted_bins
        keys = self.bin_ids(extra_xy)
        if self.hit_bins:
            keys = np.concatenate((keys, np.fromiter(self.hit_bins.values(), dtype=np.int64)))
        self.extra_bins = np.sort(keys)

    @staticmethod
    def contains(keys, ids):
        idx = np.searchsorted(keys, ids)
        valid = idx < len(keys)
        valid[valid] = keys[idx[valid]] == ids[valid]
        return valid

    def bin_ids(self, xy):
        bins = np.rint(xy / self.pitch).astype(np.int64)
        return (bins[:, 0] << 32) + (bins[:, 1] & 0xFFFFFFFF)

    def votes(self, history, keys, stamp):
        policy = self.policy
        ready = []
        for k in keys:
            first, last, count = history.get(k, (stamp, stamp, 0))
            if stamp - last > policy.max_gap_s:
                first, count = stamp, 0
            history[k] = (first, stamp, count + 1)
            if count + 1 >= policy.min_sweeps and stamp - first >= policy.confirm_s:
                ready.append(k)
                del history[k]
        for k in list(history):
            if stamp - history[k][1] > policy.max_gap_s:
                del history[k]
        return ready

    def through(self, origin, rays, heading, mount):
        # Only a real crossing with another beam on the other side counts.
        # Do not bridge a missing angular sector, range edge or nearer object.
        if len(rays) < 3 or not len(self.occupied):
            self.crossings.clear()
            return [], []
        ranges = np.linalg.norm(rays, axis=1)
        angles = np.arctan2(rays[:, 1], rays[:, 0])
        order = np.argsort(angles)
        a = angles[order]
        r = ranges[order]
        step = np.median(np.diff(a))
        if not 0 < step <= math.radians(self.policy.max_spacing_deg):
            self.crossings.clear()
            return [], []
        a = np.r_[a[-1] - math.tau, a, a[0] + math.tau]
        r = np.r_[r[-1], r, r[0]]
        dx = self.xy[:, 0] - origin[0]
        dy = self.xy[:, 1] - origin[1]
        radius = min(ranges.max(), self.policy.endpoint_m)
        ix = np.flatnonzero(self.active & (np.abs(dx) < radius) & (np.abs(dy) < radius))
        x, y = dx[ix], dy[ix]
        distance = np.hypot(x, y)
        azimuth = np.arctan2(y, x)
        hi = np.searchsorted(a, azimuth)
        lo = hi - 1
        res = self.grid["resolution"]
        margin = max(self.policy.end_margin_m, 2 * res)
        # A measured wall beyond the mapping horizon can still bracket a
        # nearby cell. Never extend clearing beyond that horizon or across
        # a chassis mask. Missing / invalid ranges supply no ray.
        passed = ((distance > 0.12) &
                  (np.minimum(np.minimum(r[lo], r[hi]), self.policy.endpoint_m) > distance + margin))
        # Only rays reaching beyond a cell need mask and spacing checks.
        # Keep the full visibility mask until contradictory observations
        # have revoked prior crossing votes, including failed range checks.
        reached = np.flatnonzero(passed)
        flank = (np.degrees(heading - a[hi[reached]]) + mount["yaw_deg"]) % 360
        span = np.degrees(a[hi[reached]] - a[lo[reached]])
        for start, end in mount["wheel_masks_deg"]:
            passed[reached] &= ~(((start - flank) % 360 <= span) | ((flank >= start) & (flank <= end)))
        # Only observations added over fully free floor can use the wider
        # crossing test. Static wall clearing stays at native pixel scale.
        dynamic = self.raw[self.occupied[ix]] == 0
        if not dynamic.any():
            self.crossings.clear()
        elif self.crossings:
            for point in self.xy[ix[dynamic & ~passed]].tolist():
                self.crossings.pop(tuple(point), None)
        ix = ix[passed]
        lo, hi = lo[passed], hi[passed]
        distance, azimuth = distance[passed], azimuth[passed]
        gap = a[hi] - a[lo]
        near = np.minimum(azimuth - a[lo], a[hi] - azimuth)
        span = np.degrees(gap)
        ok = (gap <= 1.6 * step) & (span <= self.policy.max_spacing_deg) & (distance * near <= res * 0.7)
        dynamic = np.flatnonzero(dynamic[passed])
        if not len(dynamic):
            return ix[ok].tolist(), []
        # Allow one skipped angular sample, with strict angular and metric
        # caps. At least one beam must intersect the live cell's half-diagonal.
        size = self.policy.surface_m
        # A temporary endpoint on known-free floor may be very close to
        # the sensor. There, the angular limit can be tighter than one
        # native pixel. Allow measured flanks within one pixel, provided
        # one passes through the pixel itself. Keep the mask, range veto,
        # neighbouring-hit veto and full time window on both paths.
        narrow = ((span[dynamic] <= 1.5 * self.policy.max_spacing_deg)
                  & (gap[dynamic] <= 4.5 * step)
                  & (distance[dynamic] * gap[dynamic] <= min(res, size / 4))
                  & (distance[dynamic] * near[dynamic] <= min(res, size / 4) / 2))
        eligible = narrow | (
            (span[dynamic] <= self.policy.max_spacing_deg)
            & (gap[dynamic] <= 2.25 * step)
            & (distance[dynamic] * gap[dynamic] <= 2 * size)
            & (distance[dynamic] * near[dynamic] <= size / math.sqrt(2))
        )
        return ix[ok].tolist(), ix[dynamic[eligible]].tolist()

    def crossed_edits(self, indices, hits, stamp):
        # Sample phase varies from sweep to sweep. Keep only recent direct
        # crossings, and require a fresh crossing on the deciding revolution.
        policy = self.policy
        cutoff = stamp - 3 * policy.confirm_s
        if not self.crossings and not len(indices):
            return
        # Small changes in registration can place a return in an adjacent
        # confirmation bin. Treat those as contradictory observations too.
        protected = {(x + i, y + j) for x, y in hits
                     for i in (-1, 0, 1) for j in (-1, 0, 1)}
        for point, times in list(self.crossings.items()):
            while times and times[0] < cutoff:
                times.popleft()
            if not times or tuple(round(v / self.pitch) for v in point) in protected:
                del self.crossings[point]
        for j in indices:
            point = tuple(self.xy[j].tolist())
            if tuple(round(v / self.pitch) for v in point) in protected:
                continue
            times = self.crossings.setdefault(point, deque())
            times.append(stamp)
            if len(times) >= policy.min_sweeps and stamp - times[0] >= policy.confirm_s:
                del self.crossings[point]
                yield point, int(self.occupied[j])

    def consecutive_crossings(self, free, hits, stamp):
        """Fast path only for a directly crossed pixel on consecutive sweeps.

        An adjacent endpoint can be the same obstacle with a little pose
        error. Never bridge a missed sweep or combine sparse flank votes.
        """
        protected = {(x+i, y+j) for x,y in hits for i in (-1,0,1) for j in (-1,0,1)}
        previous, self.direct = self.direct, {}
        ready = set()
        for point in free:
            if tuple(round(v/self.pitch) for v in point) in protected:
                continue
            last, n = previous.get(point, (stamp, 0))
            dt = stamp-last
            if not .05 <= dt <= self.policy.direct_gap_s:
                n = 0
            if n+1 >= self.policy.direct_sweeps:
                ready.add(point)
            else:
                self.direct[point] = (stamp, n+1)
        return ready

    def observe(self, grid, scan, pose, geometry):
        stamp = scan["stamp"]
        if self.last is not None and stamp <= self.last:
            return
        if self.last is not None and stamp - self.last > self.policy.max_gap_s:
            self.reset_votes()
        self.last = stamp
        pts = scan_points(scan, geometry, degrees_per_bin=0.5, max_range=self.policy.sensor_m)
        if not len(pts):
            self.crossings.clear()
            self.direct.clear()
            return
        if self.grid is not grid:
            self.index(grid)
        mount = geometry["lidar"]
        rot = rotation(pose[2])
        origin = np.array([mount["x"], mount["y"]]) @ rot + pose[:2]
        world = pts @ rot + pose[:2]
        rays = world - origin
        # Keep actual ranges for crossing tests. Clipping distant returns to
        # 6 m before voting would create a ring of fictitious endpoints.
        _, inside = pixels(grid, world)
        endpoints = world[inside & (np.sum(rays*rays, axis=1) <= self.policy.endpoint_m**2 + 1e-10)]
        bins = np.rint(endpoints / self.pitch).astype(np.int64)
        ids = self.bin_ids(endpoints)
        # Use the actual return closest to the bin centre. Scan direction
        # must not bias thin objects towards the last ray of a sweep.
        err = np.sum((endpoints - bins * self.pitch) ** 2, axis=1)
        hits = {tuple(bins[i].tolist()): endpoints[i] for i in np.argsort(err)[::-1]}
        valid = self.contains(self.present, ids)
        if len(self.extra_bins):
            valid |= self.contains(self.extra_bins, ids)
        known = set(map(tuple, bins[valid].tolist()))
        free = {}
        strict, sparse = self.through(origin, rays, pose[2], mount)
        for j in strict:
            point = tuple(self.xy[j].tolist())
            if tuple(round(v / self.pitch) for v in point) not in hits:
                free[point] = int(self.occupied[j])
        # Do not accumulate evidence across an intervening contradictory ray.
        for p in list(self.negative):
            if tuple(round(v / self.pitch) for v in p) in hits:
                del self.negative[p]
        lost = self.consecutive_crossings(free, hits, stamp)
        lost.update(self.votes(self.negative, free, stamp))
        for point, i in self.crossed_edits(sparse, hits, stamp):
            free[point] = i
            lost.add(point)
        won = self.votes(self.positive, hits.keys() - known, stamp)
        if not lost and not won:
            return
        for point in lost:
            i = free[point]
            self.direct.pop(point, None)
            self.crossings.pop(point, None)
            self.negative.pop(point, None)
            for old in self.added.pop(i, ()):
                self.hit.remove(old)
                del self.hit_bins[old]
            if 66 <= self.raw[i] <= 100:
                self.clear.add(point)
                self.removed.setdefault(i, set()).add(point)
        if won:
            points = np.array([hits[k] for k in won])
            idx, _ = pixels(grid, points)
            for i, p, key in zip(idx.tolist(), points.tolist(), self.bin_ids(points).tolist()):
                self.clear.difference_update(self.removed.pop(i, ()))
                point = tuple(p)
                self.hit.add(point)
                self.hit_bins[point] = key
                self.added.setdefault(i, set()).add(point)
        self.grid = None
        self.dirty = True
