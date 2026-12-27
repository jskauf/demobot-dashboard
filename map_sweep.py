"""A single supervised, gyro-measured turn for an explicit saved-map selection."""
from dataclasses import dataclass
import math
import secrets
import threading
import time

from map_library import NeedsSeed, SweepUnmatched
from map_matching import scan_points, match_scan

CLEARANCE = 0.10  # extra space beyond the furthest corner during an in-place turn
LEASE = 0.85


class SparseFrame(NeedsSeed):
    """A fresh scan with too few usable rays, after checking every obstacle."""


@dataclass
class LidarPause:
    started: float
    wall: float
    turn: float
    last_id: int
    last_stamp: float
    good: int = 0

    def recovered(self, data, gyro, turn, now, sparse):
        scan = data['lidar']
        elapsed = now-self.started
        if elapsed > 1.05 or abs(turn-self.turn) > .12:
            raise NeedsSeed('Turn stopped. Could not settle after LiDAR dropout.')
        if scan['id'] != self.last_id:
            if sparse or scan['stamp'] <= self.last_stamp:
                raise NeedsSeed('Turn stopped. LiDAR coverage lost.')
            self.last_id, self.last_stamp = scan['id'], scan['stamp']
            if scan['stamp'] > self.wall:
                self.good += 1
        if not self.good and elapsed > .35:
            raise NeedsSeed('Turn stopped. Waiting for fresh LiDAR.')
        motor, mapping = data['drive'], data['mapping']
        return (not sparse and self.good >= 2 and motor['rpm'] == [0,0] and
                min(motor['rpm_stamp_ms'], mapping.get('wheel_stamp_ms') or 0) > self.wall*1000 and
                abs(gyro['rate']) < .025)


def vet(data, gyro, layout, now, wall, *, level=0):
    drive = data.get('drive') or {}
    lidar = data.get('lidar') or {}
    mapping = data.get('mapping') or {}
    if not (drive.get('online') and not drive.get('fault') and not drive.get('estop')
            and level in (0, 1) and drive.get('level') == level and not drive.get('pin')
            and 0 <= wall - (drive.get('rpm_stamp_ms') or 0)/1000 <= .8):
        raise NeedsSeed('Scan paused. Check drive, E-stop and Slow speed.' if level == 0 else
                        'Turn paused. Check drive, E-stop and Medium speed.')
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

    if len(scan_points(lidar, layout)) < 15:
        raise SparseFrame('Too few LiDAR readings')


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
        raise NeedsSeed('Incomplete 360° view')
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
    views: tuple = ()


@dataclass(frozen=True)
class TurnEnd:
    yaw: float
    epoch: float
    odom: list
    finished: float
    scan: dict


class MapSweep:
    def __init__(self,lock,read,drive,send,update):
        self.lock,self.read,self.drive,self.send,self.update = lock,read,drive,send,update
        # Heartbeats must remain responsive during the blocking, disarmed
        # stop confirmation. Never take the drive lock inside this lock.
        self.lease_lock = threading.Lock()
        self.key = None
        self.deadline = 0.
        self.started = False
        self.searching = False

    def request(self,key):
        # Caller holds drive_lock. Do not accept late heartbeats or run on startup.
        with self.lease_lock:
            self.key = key
            self.deadline = time.monotonic()+LEASE

    def beat(self,key):
        with self.lease_lock:
            if not self.key or not secrets.compare_digest(self.key,key) or time.monotonic() >= self.deadline:
                return False
            self.deadline = time.monotonic()+LEASE
            return True

    def cancel(self):
        with self.lock:
            with self.lease_lock:
                self.key = None
            self.searching = False
            self._stop()

    def _stop(self):
        with self.lock:
            if self.started:
                # Send Stop immediately. The controller may need several
                # 220 ms confirmation windows to report exact zero and disabled.
                for attempt in range(1, 6):
                    code, reply = self.drive('/stop',{})
                    if (code == 200 and reply.get('online') and reply.get('armed') is False
                            and reply.get('rpm') == [0, 0]):
                        self.started = False
                        print('Scan stop confirmed, attempt', attempt, flush=True)
                        break
                    print('Scan stop pending, attempt', attempt, 'status', code, flush=True)
                if self.started:
                    raise RuntimeError('Could not confirm Stop. Check the physical E-stop.')

    def check(self):
        with self.lease_lock:
            if not self.key:
                raise NeedsSeed('Scan cancelled')
            if time.monotonic() >= self.deadline:
                raise NeedsSeed('Scan paused · dashboard heartbeat expired')

    def search_turn(self, delta, reference, label):
        """Turn in place once under the same visible-page lease. Stop between legs."""
        if not .1 <= abs(delta) <= math.pi/2:
            raise NeedsSeed('Invalid search angle')
        with self.lock:
            self.check()
            self.searching = True
        return self._turn([0., abs(delta)], 1 if delta>0 else -1, reference, label)

    def _turn(self, targets, direction, reference=None, label=None, *, keep_lease=False):
        views = []
        owner = secrets.token_hex(6)
        start = time.monotonic()
        origin = epoch = base = None
        previous = last_progress = None
        next_angle = 0
        holding = start
        armed_at = arm_request_ms = None
        pause = None
        pauses = 0
        turn = 0.
        interrupted = None
        try:
            while True:
                with self.lock:
                    self.check()
                    now = time.monotonic()
                    if now-start > (16 if reference else 48):
                        raise NeedsSeed('Turn timed out')
                    data, gyro, layout = self.read()
                    wall = time.time()
                    sparse = False
                    try:
                        vet(data,gyro,layout,now,wall)
                    except SparseFrame:
                        # Nothing else can enter this path. All interlocks and
                        # individual short returns have already been checked.
                        if not self.started or not next_angle or not data['drive']['armed']:
                            raise
                        sparse = True
                    odom = data['mapping']['odom_pose']
                    motor = data['drive']
                    if origin is None:
                        origin,epoch,base = gyro['yaw'],gyro['epoch'],list(odom)
                        previous,last_progress = 0.,now
                        if reference:
                            from map_library import nearby
                            if (epoch != reference.epoch or abs(origin-reference.yaw) > .035 or
                                    not nearby(base, reference.odom, .03, .04)):
                                raise NeedsSeed('Search stopped. Starting position changed.')
                    turn = direction*(gyro['yaw']-origin)
                    if (epoch != gyro['epoch'] or not -.04 <= turn <= targets[-1]+.08 or
                        abs(gyro['rate']) > .58 or abs(turn-previous) > .15 or
                        math.dist(base[:2],odom[:2]) > .04 or
                        abs(math.remainder(odom[2]-base[2]-direction*turn, math.tau)) > .14):
                        raise NeedsSeed('Turn stopped. Unexpected motion.')
                    if motor.get('driver') not in (None,'','web:'+owner):
                        raise NeedsSeed('Another controller is active')
                    if abs(sum(motor['rpm'])) > 2 or max(map(abs,motor['rpm'])) > 9:
                        raise NeedsSeed('Unexpected wheel speed')
                    if sparse or pause is not None:
                        if turn < previous-.035:
                            raise NeedsSeed('Turn reversed during LiDAR pause')
                        self.check()
                        code, reply = self.send(owner, 0)
                        if (not motor['armed'] or code != 200 or not reply.get('mine') or
                                not reply.get('armed') or reply.get('estop') or reply.get('fault')):
                            raise NeedsSeed('Turn interrupted during LiDAR pause')
                        if pause is None:
                            pauses += 1
                            if pauses > 2:
                                raise NeedsSeed('Turn stopped. Repeated LiDAR dropouts.')
                            scan = data['lidar']
                            pause = LidarPause(now, wall, turn, scan['id'], scan['stamp'])
                            print('360 paused', round(math.degrees(turn),1), 'degrees, LiDAR frame',
                                  scan['id'], 'points', len(scan['points']), flush=True)
                        if pause.recovered(data, gyro, turn, now, sparse):
                            print('360 LiDAR recovered', pause.good, 'frames after',
                                  round(now-pause.started, 3), 's at zero RPM', flush=True)
                            pause = None
                            last_progress = now
                            if holding is not None:
                                holding = now
                    elif not self.started:
                        if motor['armed'] or motor['rpm'] != [0,0] or abs(gyro['rate']) > .03:
                            raise NeedsSeed('Park and disarm BotBox first')
                        # Enabling takes ~300 ms on the same thread that polls
                        # RPM every 500 ms. Start near the beginning of a sample
                        # interval so odometry stays fresh through that gap.
                        if now - start > 3.0:
                            raise NeedsSeed('Waiting for a fresh wheel reading before arming')
                        if now - start >= 1.5 and 0 <= time.time()*1000-motor['rpm_stamp_ms'] <= 150:
                            code, live = self.drive('/status')
                            if (code != 200 or live.get('driver') or live.get('armed') or live.get('fault')
                                    or live.get('estop') or live.get('rpm') != [0,0] or not live.get('online')
                                    or live.get('level') != 0 or live.get('pin')):
                                raise NeedsSeed('Drive state changed')
                            self.check()
                            arm_request_ms = time.time()*1000
                            if not 0 <= arm_request_ms-(live.get('rpm_stamp_ms') or 0) <= 180:
                                raise NeedsSeed('Wheel reading expired before arming')
                            self.started = True
                            code,_ = self.drive('/arm',{})
                            if code != 200:
                                raise NeedsSeed('Cannot arm for scan')
                            armed_at = time.monotonic()
                    elif not motor['armed']:
                        if next_angle or now-armed_at > 1.3:
                            raise NeedsSeed('Drive stopped')
                    elif next_angle == 0 and min(motor['rpm_stamp_ms'],
                            data['mapping'].get('wheel_stamp_ms') or 0) <= arm_request_ms:
                        # No turn until both drive and ROS have a post-arm sample.
                        if now-armed_at > 1.3:
                            raise NeedsSeed('Waiting for wheel feedback after arming')
                    elif next_angle == 0 or turn >= targets[next_angle]-.014:
                        if holding is None:
                            self.send(owner,0)
                            holding = now
                        if (now-holding > .65 and abs(gyro['rate']) < .025 and motor['rpm']==[0,0]
                                and data['lidar']['stamp'] > time.time()-.32):
                            views.append((gyro['yaw'],data['lidar']))
                            if next_angle == len(targets)-1:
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
                        w = -direction*(.25 if targets[next_angle]-turn < .10 else .5)
                        code,reply = self.send(owner,w)
                        if code!=200 or not reply.get('mine') or not reply.get('armed') or reply.get('estop') or reply.get('fault'):
                            raise NeedsSeed('Scan interrupted')
                    self.update(message='Paused · checking LiDAR…' if pause else
                                'Checking clearance…' if not self.started else
                                f'{label} · {max(0,round(math.degrees(turn)))}° / {round(math.degrees(targets[-1]))}°' if label else
                                f'Scanning · {max(0,round(math.degrees(turn)))}° / 360°')
                time.sleep(.065)
        except Exception as error:
            interrupted = error
            raise
        finally:
            # Stop first, preserving both reasons if confirmation also fails.
            try:
                if (reference or keep_lease) and interrupted is None:
                    self._stop()
                    self.check()
                else:
                    self.cancel()
            except RuntimeError as stop_error:
                if interrupted is not None:
                    raise RuntimeError(f'{stop_error} Scan interrupted: {interrupted}') from interrupted
                raise
            finally:
                if interrupted is not None:
                    print('Scan aborted at', round(math.degrees(turn), 1), 'degrees:', interrupted, flush=True)
        return views, layout, TurnEnd(gyro['yaw'], epoch, list(odom), now, views[-1][1])

    def run(self,grid, *, keep_lease=False):
        # Always stop and disarm. Only an explicit auto-locate may keep the
        # original heartbeat alive to evaluate one additional viewpoint.
        views, layout, end = self._turn([i*math.pi/4 for i in range(9)], 1, keep_lease=keep_lease)
        self.update(message='Matching 360° scan…')
        combined,virtual = panorama(views,end.yaw,layout)
        result = match_scan(grid,combined,virtual)
        print('360 match', result['status'], 'score', result.get('score'), 'margin', result.get('margin'),
              'rays', result.get('rays'), 'pose', result.get('pose'), flush=True)
        if result['status'] != 'matched':
            reason = result.get('reason') or 'No reliable map match'
            error = SweepUnmatched(reason, end.odom, end.finished, views)
            error.end = end
            raise error
        return SweepMatch(list(map(float,result['pose'])), combined, virtual,
                          end.scan, end.odom, end.finished, tuple(views))
