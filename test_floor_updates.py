"""Stationary and moving map revisions with synthetic rays, no hardware."""

from base64 import b64encode, b64decode
from io import BytesIO
from pathlib import Path
import json
import math
import tempfile
import threading
import unittest
from unittest.mock import patch
import zlib

import numpy as np
from PIL import Image

from floor_updates import Edits, Evidence, pixels
from map_library import MapLibrary

geometry = {
    "lidar": dict(x=0, y=0, yaw_deg=0, wheel_masks_deg=[[70, 110]]),
    "footprint": [[0.10, 0.10], [0.10, -0.10], [-0.10, -0.10], [-0.10, 0.10]],
}


def grid(occupied=False):
    cells = np.zeros((400, 400), dtype=np.uint8)
    if occupied:
        cells[200, 300] = 100
    return dict(
        width=400, height=400, origin=[-2.005, -2.005, 0], resolution=0.01, raw_cells=cells.tobytes()
    )


def at(g, raw, xy=(1.0, 0.0)):
    idx, valid = pixels(g, np.array([xy]))
    assert valid[0]
    return raw[idx[0]]


def sweep(stamp, d):
    return dict(stamp=stamp, points=[[k % 360, d, 20] for k in range(-4, 5)])


class Changes(unittest.TestCase):
    def setUp(self):
        self.g = grid()
        self.e = Evidence(Edits())
        self.t = 10.0

    def series(self, r, pose=(0.0, 0.0, 0.0), count=15):
        for _ in range(count):
            self.t += 0.1
            self.e.observe(self.g, sweep(self.t, r), pose, geometry)

    def cell(self):
        return at(self.g, self.e.freeze().apply(self.g))

    def test_stationary_turn_away_reload_then_clear(self):
        self.series(1.0, count=8)
        self.assertEqual(self.cell(), 0)
        self.series(1.0)
        self.assertEqual(self.cell(), 100)
        self.series(1.7, (0, 0, math.pi / 2), count=50)
        self.assertEqual(self.cell(), 100)
        self.e = Evidence(Edits.load(json.loads(json.dumps(self.e.freeze().dump()))))
        self.assertEqual(self.cell(), 100)
        self.series(0.56)
        self.assertEqual(self.cell(), 100)
        self.series(1.6, count=2)
        self.assertEqual(self.cell(), 100)
        self.series(1.6, count=1)
        self.assertEqual(self.cell(), 0)

    def test_old_wall_same_evidence_budget_as_fresh_wall(self):
        self.g = grid(True)
        self.series(1.6)
        self.assertEqual(self.cell(), 0)
        self.e = Evidence(Edits.load(self.e.freeze().dump()))
        self.assertEqual(self.cell(), 0)
        self.series(1.0)
        self.assertEqual(self.cell(), 100)

    def test_far_returns_clear_nearby_crossings_without_creating_endpoints(self):
        from map_matching import scan_points
        self.assertEqual(len(scan_points(sweep(10, 9.), geometry)), 0)
        for base, seed in [(grid(True), Edits()), (grid(), Edits(hit=[[1,0]]))]:
            self.g, self.e = base, Evidence(seed)
            self.series(9., count=2)
            self.assertEqual(self.cell(), 100)
            self.series(9., count=1)
            self.assertEqual(self.cell(), 0)
            self.assertFalse(self.e.hit)
            self.series(1.)
            self.assertEqual(self.cell(), 100)

    def test_direct_vote_breaks_on_gap_turn_empty_scan_or_occluder(self):
        for interruption in ('gap','turn','empty','near','adjacent','duplicate'):
            with self.subTest(interruption=interruption):
                self.g,self.e=grid(True),Evidence(Edits())
                self.series(1.7,count=2)
                if interruption=='gap':
                    self.t+=.25
                elif interruption=='turn':
                    self.series(1.7,(0,0,math.pi/2),count=1)
                elif interruption=='duplicate':
                    self.e.observe(self.g, sweep(self.t,1.7),[0,0,0],geometry)
                    self.assertEqual(self.cell(),100)
                    continue
                else:
                    self.t+=.1
                    packet=sweep(self.t,1.7)
                    if interruption=='empty':
                        packet['points']=[]
                    elif interruption=='adjacent':
                        packet['points'].append([2.5,1.,30])
                    else:
                        packet=sweep(self.t,.4)
                    self.e.observe(self.g,packet,[0,0,0],geometry)
                self.series(1.7,count=2)
                self.assertEqual(self.cell(),100)
                self.series(1.7,count=1)
                self.assertEqual(self.cell(),0)

    def test_far_beams_never_paint_a_ring_or_clear_beyond_local_range(self):
        raw = bytearray(1200*400)
        raw[200*1200+825] = 100
        self.g = dict(grid(), width=1200, raw_cells=bytes(raw))
        self.series(9.)
        self.assertFalse(self.e.hit)
        self.assertFalse(self.e.clear)

    def test_far_rays_require_valid_flanks_and_respect_a_nearer_hit(self):
        for bad in (None, [0, 12.1, 30], [0, 8, 0], [0, .7, 35], [0, 1.04, 20]):
            self.g, self.e = grid(True), Evidence(Edits())
            for _ in range(16):
                self.t += .1
                scan = sweep(self.t, 8)
                scan['points'] = [p for p in scan['points'] if p[0] != 0]
                if bad:
                    scan['points'].append(bad)
                self.e.observe(self.g, scan, [0,0,0], geometry)
            self.assertEqual(self.cell(), 100, bad)

    def test_far_returns_do_not_cross_a_mask_even_for_a_source_cell(self):
        self.g = grid(True)
        masked = dict(geometry, lidar=dict(geometry['lidar'], wheel_masks_deg=[[.05, .1]]))
        self.sparse(half=.3, distance=9., layout=masked, count=22)
        self.assertEqual(self.cell(), 100)

    def test_missing_invalid_rays_and_angular_gaps_are_not_free(self):
        self.g = grid(True)
        for i in range(50):
            s = sweep(20 + i * 0.1, 1.8)
            s["points"] = [p for p in s["points"] if 1 < p[0] < 359] + [[0, 1.8, 0], [0, 0, 12]]
            self.e.observe(self.g, s, (0, 0, 0), geometry)
        self.assertEqual(self.cell(), 100)

    def sparse(self, *, half=.7, distance=1.8, layout=geometry, count=14, extra=()):
        # The stored point falls between beams, outside the native 7 mm test.
        for _ in range(count):
            self.t += .1
            points = [[(side * (half + .7 * j)) % 360, distance, 20]
                      for j in range(4) for side in (-1, 1)]
            self.e.observe(self.g, dict(stamp=self.t, points=points + list(extra)),
                           (0, 0, 0), layout)

    def test_reloaded_temporary_hit_clears_with_repeated_bracketing_beams(self):
        self.e = Evidence(Edits.load(Edits(hit=[[1, 0]]).dump()))
        self.sparse(count=5)
        self.assertEqual(self.cell(), 100)
        self.sparse()
        self.assertEqual(self.cell(), 0)
        self.assertEqual(self.e.freeze().dump()['clear'], [])
        self.assertEqual(at(self.g, Edits.load(self.e.freeze().dump()).apply(self.g)), 0)

    def test_sparse_crossings_never_clear_source_or_unknown_cells(self):
        for value in (100, 255, 33):
            with self.subTest(value=value):
                raw = bytearray(400**2)
                raw[200 * 400 + 300] = value
                self.g = dict(grid(), raw_cells=bytes(raw))
                self.e = Evidence(Edits(hit=[[1, 0]]))
                self.sparse()
                self.assertEqual(self.cell(), 100)
                self.assertIn((1., 0.), self.e.hit)
                self.assertFalse(self.e.clear)

    def test_close_crossing_requires_pixel_coverage_and_clear_original_floor(self):
        point = (.24, 0.)
        for source, half, flank, clear in [
                (0, 1.08, 9., True), (0, 1.30, 9., False),
                (0, 1.08, .28, False), (100, 1.08, 9., False),
                (255, 1.08, 9., False)]:
            with self.subTest(source=source, half=half, flank=flank):
                raw = bytearray(400**2)
                raw[200 * 400 + 224] = source
                self.g = dict(grid(), raw_cells=bytes(raw))
                self.e = Evidence(Edits(hit=[point]))
                self.sparse(half=half, distance=flank, count=9)
                self.assertIn(point, self.e.hit)
                self.sparse(half=half, distance=flank, count=6)
                self.assertEqual(point not in self.e.hit, clear)
                self.assertFalse(self.e.clear)

    def test_gaps_and_blocked_flanks_cannot_clear_transient_hits(self):
        masked = dict(geometry, lidar=dict(geometry['lidar'], wheel_masks_deg=[[0, .2]]))
        for opts in (dict(half=2.),dict(distance=.65),dict(distance=1.04),
                     dict(extra=[[.5, .7, 20]]),dict(extra=[[1.5, 1., 20]]),
                     dict(layout=masked)):
            with self.subTest(opts=opts):
                self.e = Evidence(Edits(hit=[[1, 0]]))
                self.sparse(**opts)
                self.assertEqual(self.cell(), 100)

    def test_occlusion_and_scan_outage_reset_temporary_votes(self):
        self.e = Evidence(Edits(hit=[[1, 0]]))
        self.sparse(count=8)
        self.sparse(distance=.4, count=1)
        self.sparse(count=7)
        self.assertEqual(self.cell(), 100)
        self.t += .5
        self.sparse(count=7)
        self.assertEqual(self.cell(), 100)
        self.sparse()
        self.assertEqual(self.cell(), 0)

    def test_duplicate_and_isolated_hits(self):
        for i in range(40):
            self.e.observe(self.g, sweep(10 + i // 10, 1.0), (0, 0, 0), geometry)
        self.assertEqual(self.cell(), 0)

    def test_partial_clear_preserves_other_wall_in_same_bin(self):
        g = grid(True)
        cells = bytearray(g['raw_cells'])
        cells[200 * 400 + 301] = 100
        self.g = dict(g, raw_cells=bytes(cells))
        self.e = Evidence(Edits(clear=[[1., 0.]]))
        self.series(1.)
        self.assertEqual(self.cell(), 0)
        self.assertEqual(at(self.g, self.e.freeze().apply(self.g), (1.01, 0.)), 100)
        # A new source can remove the other wall without changing geometry.
        self.g = g
        self.series(1.)
        self.assertEqual(self.cell(), 100)

    def test_incremental_edits_match_full_reprojection(self):
        # Two different world hits share a pixel. Include edits outside
        # the original tile, which become relevant when the floor grows.
        seed = Edits(hit=[[1., 0.], [1.002, .001], [2.45, 0.]],
                     clear=[[-1., 0.], [2.41, 0.]])
        cached, rebuilt = Evidence(seed), Evidence(seed)
        for i in range(96):
            if i == 20:
                self.g = grid(True)
            if i == 46:
                self.g = dict(grid(), origin=[2.995, -2.005, math.pi / 2])
            if i == 70:
                self.g = dict(grid(), resolution=.02, origin=[-4.01, -4.01, 0])
            frame = sweep(10 + i * .1, 1.7 if (i // 16) % 2 == 0 else 1.)
            rebuilt.grid = rebuilt.base = rebuilt.geometry = None
            for engine in (cached, rebuilt):
                engine.observe(self.g, frame, (0, 0, 0), geometry)
            for attr in ('hit', 'clear', 'positive', 'negative', 'crossings'):
                self.assertEqual(getattr(cached, attr), getattr(rebuilt, attr), (i, attr))
            self.assertEqual(cached.freeze().apply(self.g), rebuilt.freeze().apply(self.g))
            if i == 15:
                self.assertIn((2.45, 0.), cached.hit)
                self.assertNotIn((1., 0.), cached.hit)
                self.assertNotIn((1.002, .001), cached.hit)

    def test_steady_travel_and_grid_shift(self):
        for i in range(26):
            self.e.observe(self.g, sweep(i * 0.1, 1 - i * 0.015), (i * 0.015, 0, 0), geometry)
        self.assertEqual(self.cell(), 100)
        self.g = dict(self.g, origin=[1.995, -2.005, math.pi / 2])
        self.assertEqual(self.cell(), 100)
        self.series(1.7)
        self.assertEqual(self.cell(), 0)

    def test_unknown_never_becomes_free_from_old_clear(self):
        g = dict(self.g, raw_cells=bytes([255]) * (400 * 400))
        self.assertEqual(at(g, Edits(clear=[[1, 0]]).apply(g)), 255)

    def test_unverified_or_drifting_pose_blocks_learning(self):
        import dashboard as d

        for blocked, status in [
            (True, {}),
            (False, dict(drift=True)),
            (False, dict(ambiguous=True)),
            (False, dict(state="disagree")),
        ]:
            with (
                patch.object(d.map_library, "unverified", blocked),
                patch.object(d.map_library, "position_status", status),
            ):
                self.assertFalse(d.floor_trusted())

    def test_planner_image_and_persistent_saved_floor(self):
        import dashboard as d

        payload = dict(self.g)
        payload["cells"] = b64encode(zlib.compress(payload.pop("raw_cells"))).decode()
        self.series(1.0)
        edits = self.e.freeze()
        with (
            patch.object(d, "samples", {}),
            patch.object(d, "floor_edits", edits),
            patch.object(d, "map_reset", dict(ticket=12, pending=False)),
            patch.object(d, "bulk_revision", 0),
            tempfile.TemporaryDirectory() as folder,
        ):
            base, current, pair = d.decode_grid(payload)
            self.assertIs(current, edits)
            d.record("source_grid", base)
            d.publish_grid(pair)
            tile, packet = pair
            self.assertEqual(at(self.g, zlib.decompress(b64decode(packet["cells"]))), 100)
            self.assertEqual(at(self.g, d.sample("follow_grid")[1]["raw_cells"]), 100)

            def red(tile):
                return Image.open(BytesIO(b64decode(tile["png"]))).convert("RGB").getpixel((300, 199))[0]

            self.assertEqual(red(tile), 40)
            self.assertEqual(red(d.map_snapshot()[0]), 177)
            d.record("map_pose", dict(pose=[0, 0, 0]))
            lib = MapLibrary(Path(folder), threading.RLock(), d.map_snapshot, lambda a: "", lambda: None)
            lib.capture_floor = d.capture_floor

            def store(action, path):
                for suffix in ("data", "posegraph"):
                    (path / ("graph." + suffix)).write_bytes(b"graph")

            lib.ros = store
            path, _ = lib.save("Synthetic")
            self.assertEqual(red(lib.preview(path.name)), 177)
            self.assertEqual(red(lib.display_preview(path.name)), 40)
            d.invalidate_loaded_map()
            self.assertEqual(red(d.decode_grid(payload)[2][0]), 177)
            d.restore_floor(path)()
            self.assertEqual(red(d.decode_grid(payload)[2][0]), 40)
