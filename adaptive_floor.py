"""Check independent saved coverage and collect repeat observations of new walls.

This module never writes to a live grid, requests motion, or matches a scan
against data learned in the same session. Navigation still sees the raw graph.
"""
import base64
from dataclasses import dataclass
import io
import math

import numpy as np
from PIL import Image

from map_alignment import rotation
from map_matching import scan_points
from wall_check import ray_evidence, summarize


CELL = .06  # world-space evidence bins, metres
MAX_BINS = 32000


@dataclass
class Witness:
    x: float
    y: float
    first: float
    last: float
    count: int = 1
    distant_views: int = 0


class FloorExtension:
    def __init__(self, saved):
        self.saved = saved
        self.pending = {}
        self.confirmed = set()
        self.last = None
        self.last_anchor = None
        self.reset_chain()

    def reset_chain(self):
        self.starts = None
        self.votes = 0

    def interrupt(self):
        self.reset_chain()
        self.last_anchor = None
        self.pending.clear()

    def observe(self, reference, frame, decision):
        # The original independent monitor always runs first. No fallback
        # can erase its drift latch, overrule dissent, or propose a correction.
        decision['source'] = 'reference'
        if not frame or decision['drift'] or decision['state'] == 'disagree':
            self.interrupt()
            return
        if self.last is not None:
            if frame.stamp <= self.last:
                return
            if frame.stamp - self.last > .45:
                self.interrupt()
        self.last = frame.stamp
        pts = scan_points(frame.scan, frame.geometry, degrees_per_bin=.5)
        if not len(pts):
            self.reset_chain()
            return
        base, hits, _ = ray_evidence(reference, pts, frame.pose)
        known, matched, dist = ray_evidence(self.saved, pts, frame.pose)
        extra = known & ~base
        check = summarize(pts, extra, matched & extra, dist)
        decision.update(extensionKnown=check['known'], extensionSupport=check['support'])
        # Do not cherry-pick a different reference when a known area
        # contradicts the reported pose, even with sparse overlap.
        conflict = base.sum() >= 12 and hits.sum() < .45 * base.sum()
        if (decision['state'] == 'unknown' and not conflict and check['state']=='agree'
                and check['median'] <= .10):
            if self.starts is None:
                self.starts = frame.stamp
            self.votes += 1
            if self.votes >= 4 and frame.stamp-self.starts >= .28:
                decision.update(check, source='saved-extension')
        else:
            self.reset_chain()

        if decision['state'] == 'agree':
            self.last_anchor = frame.stamp
        if conflict or decision['state']=='uncertain' or check['state']=='disagree':
            self.interrupt()
        elif self.last_anchor is not None and frame.stamp-self.last_anchor <= 4.:
            self.learn(pts[~(base | known)], frame)
        decision['newWallCells'] = len(self.confirmed)

    def learn(self, points, frame):
        # No single pose or burst of neighboring laser beams can qualify.
        # Require separate sweeps, displacement and a second observation
        # from the new viewpoint. The saved graph must ALSO mark a wall.
        x, y, yaw = frame.pose
        world = points @ rotation(yaw) + [x,y]
        now = frame.stamp
        for key in set(map(tuple, np.floor(world / CELL).astype(int).tolist())):
            if key in self.confirmed:
                continue
            v = self.pending.get(key)
            if v is None or now-v.last>1.5 or now-v.first>15.:
                if len(self.pending)<MAX_BINS or v:
                    self.pending[key] = Witness(x,y,now,now)
                continue
            if now-v.last < .075:
                continue
            v.last = now
            v.count += 1
            if math.hypot(x-v.x,y-v.y) >= .20:
                v.distant_views += 1
            if (v.count>=5 and now-v.first>=.6 and v.distant_views>=2
                    and len(self.confirmed) < MAX_BINS):
                self.confirmed.add(key)
                del self.pending[key]
        if len(self.pending)>2000:
            self.pending = {k:v for k,v in self.pending.items() if now-v.last<=1.5}


def vetted_preview(tile, previous, cells):
    """Build only the independent extension used by future background checks.

    Raw graph, navigation grid and preview stay lossless. Keep inherited
    wall evidence in its own coordinate system across size/origin changes.
    Unconfirmed new occupied pixels must not become positive matches.
    """
    from map_alignment import wall_distances
    if 'png' in previous:
        # The isolated checker returns a frozen preview. Rebuild its arrays
        # only on the parked save thread, outside the supervisor's locks.
        from map_matching import prepare_map
        previous = prepare_map(previous)
    with Image.open(io.BytesIO(base64.b64decode(tile['png'], validate=True))) as img:
        if img.size != (tile['width'],tile['height']):
            raise ValueError('Map geometry changed')
        rgb = np.array(img.convert('RGB'))[::-1]
    red = rgb[:,:,0]
    yy,xx = np.where((red>=39)&(red<=87))
    origin = tile['origin']
    for start in range(0,len(xx),32768):
        x,y = xx[start:start+32768],yy[start:start+32768]
        xy = (np.column_stack((x,y))+.5)*tile['resolution']
        world = xy @ rotation(origin[2]) + origin[:2]
        same = wall_distances(previous, world, [0.,0.,0.]) <= CELL
        bins = np.floor(world/CELL).astype(int)
        kept = same | np.fromiter((tuple(k) in cells for k in bins.tolist()), bool, len(x))
        rgb[y[~kept],x[~kept]] = [18,28,35]
    out = io.BytesIO()
    Image.fromarray(rgb[::-1]).save(out,format='PNG',compress_level=2)
    return {**tile, 'png':base64.b64encode(out.getvalue()).decode()}
