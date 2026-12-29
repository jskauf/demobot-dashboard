"""Offline display/control separation tests with no devices or ROS services."""
from base64 import b64decode, b64encode
from concurrent.futures import ThreadPoolExecutor
from io import BytesIO
import json
import math
import sys
import threading
import unittest
from unittest.mock import Mock, patch
import zlib

from PIL import Image

import map_display as display
from voice_wiggle import mapped_turn_clear


def payload(raw, width=32):
    return dict(width=width, height=len(raw)//width, resolution=.01, origin=[-.16, -.16, 0.],
                cells=b64encode(zlib.compress(raw, 2)).decode())


class DisplayTests(unittest.TestCase):
    def test_palette_and_orientation_equivalence(self):
        for values in ([0], [100], [255], [100, 0], [0, 255], [255, 100],
                       [255, 0, 100], [100, 255, 0, 255, 100], [0, 1, 2, 3],
                       [48, 100, 0, 255], list(range(256))):
            raw = bytes(values) * 3
            data = payload(raw, width=3)
            legacy = Image.frombytes('P', (3, len(values)), raw).transpose(Image.Transpose.FLIP_TOP_BOTTOM)
            legacy.putpalette(display.PALETTE)
            colors = legacy.getcolors(maxcolors=4)
            if colors:
                legacy = legacy.remap_palette(sorted(i for _,i in colors))
            out = BytesIO()
            legacy.save(out, format='PNG', bits=2 if colors else 8, compress_level=3)
            for cells in (raw, bytearray(raw)):
                with self.subTest(size=len(values), kind=type(cells)):
                    self.assertEqual(b64decode(display.render_map(data,cells)['png']),out.getvalue())
                    self.assertEqual(bytes(cells),raw)

    def test_lazy_json_unpack_and_copy(self):
        raw = bytes(range(256))
        data = payload(raw)
        expected = display.render_map(data, raw)
        for convert in (dict, lambda t: {**t}, lambda t: t.copy(),
                        lambda t: json.loads(json.dumps(t, allow_nan=False, separators=(',', ':'))),
                        lambda t: json.loads(json.dumps(t, indent=2))):
            tile = display.GridTile(data, raw)
            self.assertEqual(convert(tile), expected)
            self.assertEqual(tile.get('png'), expected['png'])
            self.assertEqual(set(tile.geometry()), {'width', 'height', 'resolution', 'origin'})
        with Image.open(BytesIO(b64decode(expected['png']))) as img:
            red = img.transpose(Image.Transpose.FLIP_TOP_BOTTOM).convert('RGB').getchannel('R')
            self.assertEqual(red.tobytes(), display.RED)

    def test_ingest_planning_and_turn_checks_never_render(self):
        with patch.dict(sys.modules, {'smbus2': Mock(), 'drive_stream': Mock()}):
            import dashboard as d
        raw = bytes(32*32)
        occupied = bytearray(raw)
        occupied[16*32 + 16] = 100
        with (patch.object(d, 'floor_edits', Mock(apply=Mock(return_value=bytes(occupied)))),
              patch.object(d, 'samples', {}),
              patch.object(display, 'render_map', wraps=display.render_map) as render):
            base, _, pair = d.decode_grid(payload(raw))
            tile, packet = pair
            d.publish_grid(pair)
            revision, current = d.sample('map')
            self.assertIs(current, tile)
            self.assertIs(packet['tile'], current)
            self.assertEqual(current.raw_cells, bytes(occupied))
            self.assertEqual(base['tile'].raw_cells, raw)
            self.assertEqual(zlib.decompress(b64decode(packet['cells'])), bytes(occupied))
            d.routes.grid_packet(revision, tile, d.sample('follow_grid')[1], 7)
            self.assertTrue(mapped_turn_clear(base['tile'], [0, 0, 0], .03))
            self.assertFalse(mapped_turn_clear(current, [0, 0, 0], .03))
            render.assert_not_called()
            self.assertTrue(current['png'])
            self.assertEqual(render.call_count, 1)
            self.assertNotEqual(current['png'], base['tile']['png'])
            self.assertEqual(render.call_count, 2)

    def test_render_waits_only_on_same_tile(self):
        raw = bytes(1024)
        tile = display.GridTile(payload(raw), raw)
        other = display.GridTile(payload(raw), raw)
        entered, release = threading.Event(), threading.Event()
        encode = display.render_map

        def gated(snapshot, data):
            if snapshot is tile:
                entered.set()
                self.assertTrue(release.wait(3))
            return encode(snapshot, data)

        with ThreadPoolExecutor(5) as workers, patch.object(display, 'render_map', side_effect=gated) as render:
            first = workers.submit(json.dumps, tile)
            try:
                self.assertTrue(entered.wait(1))
                second = workers.submit(dict, tile)
                self.assertEqual(workers.submit(tile.geometry).result(timeout=1)['width'], 32)
                self.assertTrue(workers.submit(other.get, 'png').result(timeout=1))
                self.assertFalse(first.done())
            finally:
                release.set()
            self.assertEqual(json.loads(first.result()), second.result())
            self.assertEqual(render.call_count, 2)

    def test_voice_exact_raw_and_png_agreement(self):
        # Exercise every grade, unknown cells and the unflipped row index.
        for value in range(256):
            cells = bytearray(32*32)
            cells[10*32 + 13] = value
            data = payload(cells)
            data['origin'][2] = theta = .4
            x, y = .135, .105
            center = [-.16 + x*math.cos(theta) - y*math.sin(theta),
                      -.16 + x*math.sin(theta) + y*math.cos(theta), 0]
            tile = display.GridTile(data, cells)
            legacy = display.render_map(data, bytes(cells))
            self.assertEqual(mapped_turn_clear(tile, center, .02),
                             mapped_turn_clear(legacy, center, .02), value)
            self.assertEqual(mapped_turn_clear(tile, center, .02), value <= 16)
            self.assertFalse(mapped_turn_clear(tile, [-.16, -.16, 0], .02))
