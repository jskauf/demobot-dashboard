"""Brief wake acknowledgement on a stationary, armed robot."""
from base64 import b64decode
from io import BytesIO
import math
import threading
import time

from PIL import Image
from map_display import RED


def mapped_turn_clear(tile, pose, radius):
    """Check the circle swept by the footprint against the dashboard occupancy grid."""
    ox, oy, heading = tile['origin']
    dx, dy = pose[0] - ox, pose[1] - oy
    step = tile['resolution']
    cx = (math.cos(heading) * dx + math.sin(heading) * dy) / step
    cy = (-math.sin(heading) * dx + math.cos(heading) * dy) / step
    padding = radius / step + math.sqrt(.5)
    left, right = math.floor(cx - padding), math.ceil(cx + padding)
    bottom, top = math.floor(cy - padding), math.ceil(cy + padding)
    raw = getattr(tile, 'raw_cells', None)
    if raw is not None:
        # ROS rows run up from the map origin. Read the same red component
        # the preview would display without encoding and decoding a whole map.
        width, height = tile['width'], tile['height']
        if (len(raw) != width * height or left < 0 or bottom < 0 or
                right >= width or top >= height):
            return False
        return all(RED[raw[y*width + x]] >= 155
                   for y in range(bottom, top+1) for x in range(left, right+1)
                   if math.hypot(x+.5-cx, y+.5-cy) <= padding)
    with Image.open(BytesIO(b64decode(tile['png']))) as image:
        if left < 0 or bottom < 0 or right >= image.width or top >= image.height:
            return False
        region = image.crop((left, image.height - top - 1, right + 1, image.height - bottom))
        red = region.convert('RGB').getchannel('R').load()
        return all(red[x-left, top-y] >= 155
                   for y in range(bottom, top+1) for x in range(left, right+1)
                   if math.hypot(x+.5-cx, y+.5-cy) <= padding)


def check_inputs(data, layout, initial):
    motor = data.get('drive') or {}
    now = time.time() * 1000
    if (not motor.get('online') or not motor.get('armed') or motor.get('fault') or motor.get('estop')
            or motor.get('level') not in (0, 1)
            or not 0 <= now - (motor.get('rpm_stamp_ms') or 0) <= 750):
        return 'Drive unavailable'
    if initial and motor.get('rpm') != [0, 0]:
        return 'Robot is moving'
    mapping = data['mapping']
    if (not data['ros']['online'] or not mapping.get('wheels_online') or not mapping.get('pose')
            or mapping['reset']['pending'] or not mapping.get('id')
            or any(not -100 <= now - (mapping.get(k) or 0) <= 450 for k in ('pose_stamp_ms', 'pose_received_ms'))):
        return 'Waiting for a fresh map position'
    scan = data['lidar']
    if not -30 <= now - (scan.get('stamp') or 0)*1000 <= 450:
        return 'Waiting for a fresh LiDAR scan'
    lidar = layout['lidar']
    radius = max(math.hypot(x, y) for x, y in layout['footprint']) + .055
    hits = 0
    footprint = layout['footprint']
    for angle, distance, *_ in scan['points']:
        if not .12 <= distance <= 12 or any(a <= angle <= b for a, b in lidar['wheel_masks_deg']):
            continue
        th = math.radians(lidar['yaw_deg'] - angle)
        x = lidar['x'] + distance * math.cos(th)
        y = lidar['y'] + distance * math.sin(th)
        inside_chassis = all((bx-ax)*(y-ay) - (by-ay)*(x-ax) <= 0
                             for (ax, ay), (bx, by) in zip(footprint, footprint[1:] + footprint[:1]))
        if inside_chassis:
            continue
        if math.hypot(x, y) <= radius:
            return 'LiDAR return inside turning space'
        hits += 1
    if hits < 15:
        return 'Too few LiDAR returns'
    return ''


class WakeWiggle:
    def __init__(self, lock, allowed, inputs, send):
        self.lock = lock
        self.allowed = allowed
        self.inputs = inputs
        self.send = send
        self.cancelled = threading.Event()
        self.moving = False

    def _zero(self):
        if self.moving:
            self.moving = False
            self.send(0, 0)

    def cancel(self):
        with self.lock:
            self.cancelled.set()
            self._zero()

    def run(self):
        origin = None
        checked_id = None
        try:
            while not self.cancelled.is_set():
                with self.lock:
                    if not self.allowed():
                        return 'Heard · wake movement unavailable'
                    data, (map_id, tile), layout = self.inputs()
                    problem = check_inputs(data, layout, origin is None)
                    if problem:
                        return 'Heard · ' + problem
                    pose = data['mapping']['pose']
                    if origin is None:
                        origin = list(pose)
                        first = time.monotonic()
                    if not tile or map_id != data['mapping']['id']:
                        return 'Heard · map changed'
                    if map_id != checked_id:
                        radius = max(math.hypot(x, y) for x, y in layout['footprint']) + .055
                        if not mapped_turn_clear(tile, origin, radius + .035):
                            return 'Heard · turning space not clear on map'
                        checked_id = map_id
                    if (math.dist(pose[:2], origin[:2]) > .035 or
                            abs(math.remainder(pose[2] - origin[2], math.tau)) > math.radians(12)):
                        return 'Heard · map or position changed'
                    elapsed = time.monotonic() - first
                    if elapsed >= .64:
                        return 'Heard · wake wiggle complete'
                    turn = (.24 if elapsed < .32 else -.24) / (1 + data['drive']['level'])
                    self.moving = True
                    code, state = self.send(0, turn)
                    if code != 200 or not state.get('mine') or not state.get('armed'):
                        return 'Heard · ' + (state.get('error') or 'Drive unavailable')
                self.cancelled.wait(.06)
            return 'Wake movement cancelled'
        finally:
            with self.lock:
                self._zero()
