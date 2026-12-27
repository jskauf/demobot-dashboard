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
        self.series(1.6, count=4)
        self.assertEqual(self.cell(), 100)
        self.series(1.6)
        self.assertEqual(self.cell(), 0)

    def test_old_wall_same_evidence_budget_as_fresh_wall(self):
        self.g = grid(True)
        self.series(1.6)
        self.assertEqual(self.cell(), 0)
        self.e = Evidence(Edits.load(self.e.freeze().dump()))
        self.assertEqual(self.cell(), 0)
        self.series(1.0)
        self.assertEqual(self.cell(), 100)

    def test_missing_invalid_rays_and_angular_gaps_are_not_free(self):
        self.g = grid(True)
        for i in range(50):
            s = sweep(20 + i * 0.1, 1.8)
            s["points"] = [p for p in s["points"] if 1 < p[0] < 359] + [[0, 1.8, 0], [0, 0, 12]]
            self.e.observe(self.g, s, (0, 0, 0), geometry)
        self.assertEqual(self.cell(), 100)

    def test_duplicate_and_isolated_hits(self):
        for i in range(40):
            self.e.observe(self.g, sweep(10 + i // 10, 1.0), (0, 0, 0), geometry)
        self.assertEqual(self.cell(), 0)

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
