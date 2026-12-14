"""A single supervised, gyro-measured turn for an explicit saved-map selection."""
from dataclasses import dataclass
import math
import secrets
import time

from map_library import NeedsSeed
from map_matching import scan_points, match_scan

CLEARANCE = 0.10  # extra space beyond the furthest corner during an in-place turn
LEASE = 0.85


def vet(data, gyro, layout, now, wall):
    drive = data.get('drive') or {}
    lidar = data.get('lidar') or {}
    mapping = data.get('mapping') or {}
    if not (drive.get('online') and not drive.get('fault') and not drive.get('estop')
            and drive.get('level') == 0 and not drive.get('pin')
            and 0 <= wall - (drive.get('rpm_stamp_ms') or 0)/1000 <= .8):
        raise NeedsSeed('Scan paused. Check drive, E-stop and Slow speed.')
    if not gyro or not (0 <= now - gyro['stamp'] < .15 and math.isfinite(gyro['yaw']) and math.isfinite(gyro['rate'])):
        raise NeedsSeed('Waiting for the gyro')
    if not (data.get('ros',{}).get('online') and mapping.get('wheels_online') and mapping.get('odom_pose')
            and not mapping['reset']['pending'] and mapping.get('id') and
            -.05 <= wall - (mapping.get('odom_stamp_ms') or 0)/1000 <= .4):
        raise NeedsSeed('Waiting for live odometry')
    if not lidar.get('id') or not (0 <= wall - (lidar.get('stamp') or 0) <= .35):
        raise NeedsSeed('Waiting for fresh LiDAR')
    if data.get('ultrasonic_stop'):
        raise NeedsSeed('Ultrasonic stop')
    # LiDAR and sonar are mounted at different offsets from the axle.
    # Compare each return in the same frame as the rotating footprint.
    fp = layout['footprint']
    body_radius = max(math.hypot(x, y) for x, y in fp)
    if not math.isfinite(body_radius) or body_radius <= 0:
        raise NeedsSeed('Invalid robot dimensions')
    radius = body_radius + CLEARANCE
    for sensor in layout['ultrasonic']:
        reading = data['ultrasonic'].get(str(sensor['channel'])) or {}
        # sweep_inputs checks sample freshness first. Only an explicit
        # over-range echo can be skipped, never a short or unknown reading.
        raw = reading.get('raw_um')
        if (reading.get('state') == 'out_of_range' and reading.get('limit') == 'far'
                and type(raw) is int and 4_500_000 < raw < 0xffffff):
            continue
        if reading.get('state') != 'live':
            raise NeedsSeed(f"Scan paused. {sensor['name']} sensor has no valid distance.")
        distance = reading.get('meters')
        a = math.radians(sensor['yaw_deg'])
        if not distance or not math.isfinite(distance) or distance <= CLEARANCE or math.hypot(
                sensor['x'] + distance*math.cos(a), sensor['y'] + distance*math.sin(a)) < radius:
            raise NeedsSeed(f"Scan paused. {sensor['name']} detected less than 10 cm of turning clearance.")
    points = scan_points(lidar, layout)
    if len(points) < 15:
        raise NeedsSeed('Too few LiDAR readings')
    # Inspect every return, including near obstacles in nominal wheel-mask sectors.
    mount = layout['lidar']
    for angle, distance, quality in lidar['points']:
        if not (math.isfinite(angle) and math.isfinite(distance) and distance > 0):
            raise NeedsSeed('Invalid LiDAR reading')
        a = math.radians(mount['yaw_deg']-angle)
        x, y = mount['x']+distance*math.cos(a), mount['y']+distance*math.sin(a)
        if math.hypot(x,y) < radius and not all((b[0]-a[0])*(y-a[1])-(b[1]-a[1])*(x-a[0]) <= 0
                                               for a,b in zip(fp,fp[1:]+fp[:1])):
            raise NeedsSeed('Scan paused. LiDAR detected less than 10 cm of turning clearance.')


def panorama(views, final_yaw, layout):
    # Filter chassis returns in each original sensor frame, then rotate the
    # endpoints into the final robot frame. Never mask the combined panorama.
    bins = {}
    for yaw, scan in views:
        for x,y in scan_points(scan, layout):
            angle = (math.atan2(y,x) + yaw - final_yaw) % math.tau
            index = int(math.degrees(angle)//3)
            ray = (math.hypot(x,y), angle)
            if index not in bins or ray < bins[index]:
                bins[index] = ray
    if len(bins)<60 or any(sum(i//30 == q for i in bins)<10 for q in range(4)):
        raise NeedsSeed('Incomplete 360° view. Mark the position.')
    points = [(math.degrees(-a)%360, r, 1) for r,a in bins.values()]
    virtual = dict(layout, lidar=dict(layout['lidar'],x=0.,y=0.,yaw_deg=0.,wheel_masks_deg=[]))
    return {'points':points},virtual


@dataclass(frozen=True)
class SweepMatch:
    pose: list
    panorama: dict
    geometry: dict
    final_scan: dict
    odometry: list
    finished: float


class MapSweep:
    def __init__(self,lock,read,drive,send,update):
        self.lock,self.read,self.drive,self.send,self.update = lock,read,drive,send,update
        self.key = None
        self.deadline = 0.
        self.started = False

    def request(self,key):
        # Caller holds drive_lock. Do not accept late heartbeats or run on startup.
        self.key = key
        self.deadline = time.monotonic()+LEASE

    def beat(self,key):
        with self.lock:
            if not self.key or not secrets.compare_digest(self.key,key) or time.monotonic() >= self.deadline:
                return False
            self.deadline = time.monotonic()+LEASE
            return True

    def cancel(self):
        with self.lock:
            self.key = None
            if self.started:
                for _ in range(3):
                    code,_ = self.drive('/stop',{})
                    if code == 200:
                        self.started = False
                        break
                if self.started:
                    raise RuntimeError('Could not confirm Stop. Check the physical E-stop.')

    def check(self):
        if not self.key or time.monotonic() >= self.deadline:
            raise NeedsSeed('Scan cancelled or dashboard disconnected')

    def run(self,grid):
        views = []
        owner = secrets.token_hex(6)
        start = time.monotonic()
        origin = epoch = base = None
        previous = last_progress = None
        next_angle = 0
        holding = start
        armed_at = None
        try:
            while True:
                with self.lock:
                    self.check()
                    now = time.monotonic()
                    if now-start > 48:
                        raise NeedsSeed('Turn timed out')
                    data, gyro, layout = self.read()
                    vet(data,gyro,layout,now,time.time())
                    odom = data['mapping']['odom_pose']
                    motor = data['drive']
                    if origin is None:
                        origin,epoch,base = gyro['yaw'],gyro['epoch'],list(odom)
                        previous,last_progress = 0.,now
                    turn = gyro['yaw']-origin
                    if (epoch != gyro['epoch'] or not -.04 <= turn <= math.tau+.08 or
                        abs(gyro['rate']) > .58 or abs(turn-previous) > .15 or
                        math.dist(base[:2],odom[:2]) > .04 or
                        abs(math.remainder(odom[2]-base[2]-turn, math.tau)) > .14):
                        raise NeedsSeed('Turn stopped. Unexpected motion.')
                    if motor.get('driver') not in (None,'','web:'+owner):
                        raise NeedsSeed('Another controller is active')
                    if abs(sum(motor['rpm'])) > 2 or max(map(abs,motor['rpm'])) > 9:
                        raise NeedsSeed('Unexpected wheel speed')
                    if not self.started:
                        if motor['armed'] or motor['rpm'] != [0,0] or abs(gyro['rate']) > .03:
                            raise NeedsSeed('Park and disarm BotBox first')
                        if now - start >= 1.5:
                            code, live = self.drive('/status')
                            if (code != 200 or live.get('driver') or live.get('armed') or live.get('fault')
                                    or live.get('estop') or live.get('rpm') != [0,0] or not live.get('online')
                                    or live.get('level') != 0 or live.get('pin')):
                                raise NeedsSeed('Drive state changed')
                            self.check()
                            self.started = True
                            code,_ = self.drive('/arm',{})
                            if code != 200:
                                raise NeedsSeed('Cannot arm for scan')
                            armed_at = time.monotonic()
                    elif not motor['armed']:
                        if next_angle or now-armed_at > 1.3:
                            raise NeedsSeed('Drive stopped')
                    elif next_angle == 0 or turn >= next_angle*math.pi/4-.014:
                        if holding is None:
                            self.send(owner,0)
                            holding = now
                        if (now-holding > .65 and abs(gyro['rate']) < .025 and motor['rpm']==[0,0]
                                and data['lidar']['stamp'] > time.time()-.32):
                            views.append((gyro['yaw'],data['lidar']))
                            if next_angle == 8:
                                break
                            next_angle += 1
                            last_progress,previous = now,turn
                            holding = None
                        elif now-holding > 3.5:
                            raise NeedsSeed('Turn did not settle')
                    else:
                        if turn - previous >= .015:
                            previous,last_progress = turn,now
                        if now-last_progress > .85 or turn < previous-.035:
                            raise NeedsSeed('Turn stalled or reversed')
                        self.check()
                        w = -.25 if next_angle*math.pi/4-turn < .10 else -.5
                        code,reply = self.send(owner,w)
                        if code!=200 or not reply.get('mine') or not reply.get('armed') or reply.get('estop') or reply.get('fault'):
                            raise NeedsSeed('Scan interrupted')
                    self.update(message='Checking clearance…' if not self.started else f'Scanning · {max(0,round(math.degrees(turn)))}° / 360°')
                time.sleep(.065)
        finally:
            self.cancel()
        self.update(message='Matching 360° scan…')
        combined,virtual = panorama(views,gyro['yaw'],layout)
        result = match_scan(grid,combined,virtual)
        print('360 match', result['status'], 'score', result.get('score'), 'margin', result.get('margin'),
              'rays', result.get('rays'), 'pose', result.get('pose'), flush=True)
        if result['status'] != 'matched':
            raise NeedsSeed('360° scan inconclusive. Mark the position.')
        return SweepMatch(list(map(float,result['pose'])), combined, virtual,
                          views[-1][1], list(odom), now)
