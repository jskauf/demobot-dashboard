"""Lossless occupancy previews. No dashboard, ROS or motor imports."""
from base64 import b64encode
from io import BytesIO
import threading

from PIL import Image


def _palette():
    colors = bytearray()
    for cell in range(256):
        if cell > 100:
            colors.extend((18, 28, 35))
        else:
            weight = cell / 100
            colors.extend(round(a + (b - a) * weight)
                          for a, b in zip((177, 196, 194), (40, 63, 65)))
    return bytes(colors)


PALETTE = _palette()
RED = PALETTE[::3]

# The common occupancy grid has free, occupied and unknown cells. Preserve
# the sorted palette used by the general renderer and reserve 3 for a miss.
_CELL_TYPES = (0, 100, 255)
_INDEX = bytes(_CELL_TYPES.index(i) if i in _CELL_TYPES else 3 for i in range(256))
_COLORS = b''.join(PALETTE[3*i:3*i+3] for i in _CELL_TYPES)


def _indexed_preview(width, height, raw):
    if isinstance(raw, (bytes, bytearray)):
        packed = raw.translate(_INDEX)
        if 3 not in packed and 0 in packed and 1 in packed and 2 in packed:
            image = Image.frombytes('P', (width, height), packed, 'raw', 'P', 0, -1)
            image.putpalette(_COLORS)
            return image, 2
        del packed
    # Keep every grade and exact palette indexing for other grids.
    image = Image.frombytes('P', (width, height), raw).transpose(Image.Transpose.FLIP_TOP_BOTTOM)
    image.putpalette(PALETTE)
    used = image.getcolors(maxcolors=4)
    bits = 8
    if used is not None:
        image = image.remap_palette(sorted(index for _, index in used))
        bits = 2
    return image, bits


def geometry(payload):
    return dict(width=payload['width'], height=payload['height'],
                resolution=payload['resolution'], origin=list(payload['origin']))


def render_map(payload, raw):
    """Produce the same indexed, top-down PNG as the original dashboard."""
    tile = geometry(payload)
    width, height = tile['width'], tile['height']
    if (type(width) is not int or type(height) is not int or
            not 0 < width <= 4096 or not 0 < height <= 4096 or
            width * height > 12_582_912 or len(raw) != width * height):
        raise ValueError('Invalid occupancy grid dimensions')
    image, bits = _indexed_preview(width, height, raw)
    output = BytesIO()
    image.save(output, format='PNG', bits=bits, compress_level=3)
    tile['png'] = b64encode(output.getvalue()).decode('ascii')
    return tile


class GridTile(dict):
    """One immutable grid snapshot with a per-snapshot PNG cache.

    The planner only reads geometry and raw_cells. Saved-map JSON, a native
    preview request and the legacy map endpoint can ask for the PNG together.
    Their lock is private to this snapshot and never held by the publisher.
    """
    def __init__(self, payload, raw):
        super().__init__(geometry(payload), png=None)
        self.raw_cells = bytes(raw)
        self._render_lock = threading.Lock()

    def geometry(self):
        return geometry(self)

    def _render(self):
        if super().__getitem__('png') is None:
            with self._render_lock:
                if super().__getitem__('png') is None:
                    super().__setitem__('png', render_map(self, self.raw_cells)['png'])

    def __getitem__(self, key):
        if key == 'png':
            self._render()
        return super().__getitem__(key)

    def get(self, key, default=None):
        return self[key] if key in self else default

    # Defining __iter__ keeps **tile and dict(tile) on the mapping path
    # instead of copying the underlying dict without calling __getitem__.
    def __iter__(self):
        return super().__iter__()

    def items(self):
        self._render()
        return super().items()

    def values(self):
        self._render()
        return super().values()

    def copy(self):
        self._render()
        return super().copy()

    def __eq__(self, other):
        if isinstance(other, GridTile):
            return self.raw_cells == other.raw_cells and self.geometry() == other.geometry()
        self._render()
        return super().__eq__(other)

    def __ne__(self, other):
        return not self == other
