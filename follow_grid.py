"""Native occupancy checks for waypoint pivots and direct Follow windows."""
from base64 import b64decode, b64encode
import math
import subprocess
import threading
import zlib


# A direct request can advance 85 cm, reserves 13 cm of braking distance
# and uses a padded chassis radius below 46 cm. Short pivot/arc checks and
# the 65 cm search for turning room are also inside this bound. The A*
# waypoint planner still needs the full map.
PLAN_RADIUS_M = 1.50
REFRESH_DISTANCE_M = .50
GAP_HALO = 5  # Native neighbors required by gridFromPixels.isolatedGap.


class FollowWindows:
    """One pending crop and one ready result. No sensor lock during preparation."""
    def __init__(self):
        self.lock = threading.Lock()
        self.wake = threading.Event()
        self.ready = self.pending = self.building = None

    @staticmethod
    def covers(item, raw, pose, ticket, radius):
        return (item is not None and item[0] is raw and item[2]==ticket and
                math.dist(pose[:2],item[1][:2]) < radius)

    def offer(self, raw, pose, ticket):
        if not raw or not _finite_vector(pose):
            return
        with self.lock:
            if any(self.covers(item,raw,pose,ticket,REFRESH_DISTANCE_M/2)
                   for item in (self.ready,self.pending,self.building)):
                return
            self.pending = raw,tuple(pose),ticket
            self.wake.set()

    def window(self, raw, pose, ticket):
        with self.lock:
            if self.covers(self.ready,raw,pose,ticket,REFRESH_DISTANCE_M):
                return self.ready[3]
        # A cold start or a racing revision must never use an old crop.
        return crop_grid(raw,pose)

    def run(self, root, node, closed, exchange):
        proc=None
        try:
            proc=subprocess.Popen([node,str(root/'follow_runner.js'),'--prepare-grid'],cwd=root,
                                  stdin=subprocess.PIPE,stdout=subprocess.PIPE)
            while not closed.is_set():
                if not self.wake.wait(.15):
                    continue
                with self.lock:
                    self.wake.clear()
                    self.building,self.pending=self.pending,None
                raw,pose,ticket=self.building
                crop=crop_grid(raw,pose)
                packed=exchange(proc,crop,.5)
                if packed.get('id')!=raw['id'] or packed.get('offset')!=crop['crop_offset']:
                    raise ValueError('Mismatched grid response')
                del crop['cells']
                crop['prepared']=packed
                with self.lock:
                    self.ready=raw,pose,ticket,crop
                    self.building=None
        except (OSError,ValueError,KeyError,TimeoutError,EOFError,RuntimeError) as exc:
            print('Follow grid prefetch unavailable',type(exc).__name__,flush=True)
        finally:
            if proc is not None:
                if proc.poll() is None:proc.kill()
                proc.wait()
                proc.stdin.close()
                proc.stdout.close()


def _source_cells(raw, size):
    """Use the immutable bytes already decoded for the PNG when available."""
    data = raw.get('raw_cells')
    if data is None:
        decoder = zlib.decompressobj()
        data = decoder.decompress(b64decode(raw['cells'], validate=True), size + 1)
        if not decoder.eof or decoder.unused_data:
            raise ValueError('Invalid compressed occupancy grid')
    if not isinstance(data, bytes) or len(data) != size:
        raise ValueError('Incomplete occupancy grid')
    return data


def _finite_vector(values):
    return (isinstance(values, (list, tuple)) and len(values) == 3 and
            all(type(v) in (float, int) and math.isfinite(v) for v in values))


def clear_pivot(raw, pose, radius):
    """Check every native square touching a padded turn, including tangents.

    Never invoke the full decoder or fill in unknown gaps on the fast path.
    The normal planner remains responsible for all other cases.
    """
    w, h, step, origin, cells = (raw.get(k) for k in ('width','height','resolution','origin','raw_cells'))
    if (not all(type(n) is int and 0 < n <= 4096 for n in (w,h)) or
            type(step) not in (int,float) or not .01 <= step <= .20 or
            not _finite_vector(origin) or not _finite_vector(pose) or
            not isinstance(cells,bytes) or len(cells) != w*h or not 0 < radius <= 1):
        return False
    c,s = math.cos(origin[2]),math.sin(origin[2])
    dx,dy = pose[0]-origin[0],pose[1]-origin[1]
    x,y = (dx*c+dy*s)/step,(dy*c-dx*s)/step
    r = radius/step + 1e-7
    if not (r < x < w-r and r < y < h-r):
        return False
    for row in range(math.floor(y-r),math.floor(y+r)+1):
        d = max(row-y,y-row-1,0.)
        half = math.sqrt(max(0., r*r-d*d))
        first,last = math.floor(x-half), math.floor(x+half)+1
        # Only explicit, completely free cells. No unknown or occupied
        # pixels, including isolated ones inside a coarse planner cell.
        if cells.count(0,row*w+first,row*w+last) != last-first:
            return False
    return True


def crop_grid(raw, pose):
    """Return a JSON-safe native grid with the original planning cell lattice.

    Rows run from the ROS origin upwards, before the display's Y flip.
    The crop can be reused at any heading within crop_radius of crop_center.
    No padding is added at real map boundaries; the planner treats outside
    cells as unknown. Only an original edge can have a partial final stride.
    """
    width, height = raw['width'], raw['height']
    step, origin = raw['resolution'], raw['origin']
    if (not all(type(n) is int and 0 < n <= 4096 for n in (width, height)) or
            width * height > 12_582_912 or
            type(step) not in (int, float) or not .01 <= step <= .20 or
            not _finite_vector(origin) or not _finite_vector(pose)):
        raise ValueError('Invalid Follow grid or pose')
    stride = (max(width, height) + 639) // 640
    if min(width, height) < stride:
        raise ValueError('No complete planning cells')
    # Include two coarse cells of margin for cell edge tests and rounding.
    # The native halo stays outside this margin even after the robot moves.
    reach = math.ceil((PLAN_RADIUS_M + REFRESH_DISTANCE_M) / step) + 2*stride + GAP_HALO
    c, s = math.cos(origin[2]), math.sin(origin[2])
    dx, dy = pose[0] - origin[0], pose[1] - origin[1]

    def bounds(center, length):
        if not math.isfinite(center):
            raise ValueError('Invalid map coordinates')
        center = max(0., min(center, length))
        start = max(0, math.floor((center - reach)/stride) * stride)
        end = min(length, math.ceil((center + reach)/stride) * stride)
        return start, end

    x0, x1 = bounds((dx*c + dy*s) / step, width)
    y0, y1 = bounds((-dx*s + dy*c) / step, height)
    data = _source_cells(raw, width * height)
    if x0 == 0 and x1 == width:
        window = data[y0*width:y1*width]
    else:
        window = b''.join(data[i+x0:i+x1] for i in range(y0*width, y1*width, width))
    return {
        'id': raw['id'], 'width': x1-x0, 'height': y1-y0, 'resolution': step,
        'origin': [origin[0] + step*(x0*c-y0*s), origin[1] + step*(x0*s+y0*c), origin[2]],
        'stride': stride, 'cells': b64encode(zlib.compress(window, level=1)).decode('ascii'),
        'crop_center': list(pose[:2]), 'crop_radius': REFRESH_DISTANCE_M,
        'crop_offset': [x0,y0], 'source_size': [width,height],
    }
