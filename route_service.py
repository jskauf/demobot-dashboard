"""Run one waypoint route per explicit start and retain its diagnostic transitions."""

from base64 import b64decode
from collections import deque
import json
import math
import os
from pathlib import Path
import re
import secrets
import shutil
import subprocess
import threading
import time
import zlib

from home_scan import compare_home
from compute_pool import isolate_route_helpers, prefer_control_core, shorten_control_slice


# Only publish route measurements. The worker also receives a private drive lease and PIN.
DIAGNOSTIC_FIELDS = (
    'velocity', 'rpm', 'scanId', 'mapId', 'scanAgeMs', 'planAgeMs',
    'pose', 'poseStampMs', 'poseAgeMs', 'poseReceiptAgeMs', 'poseEmittedMs',
    'odomPose', 'odomStampMs', 'odomWheelSampleId', 'odomWheelStampMs',
    'rpmSampleId', 'rpmStampMs', 'rpmAgeMs',
    'standby', 'runtimeInitMs', 'workerInitMs', 'startToRunnerMs', 'startToGridMs',
    'startToMotionMs', 'gridCacheHit', 'gridBuildMs',
    'controlIntervals', 'controlMaxUs', 'controlMisses50ms',
)


def validate_start(data):
    if not isinstance(data, dict):
        raise ValueError
    owner = data.get('id')
    pin = data.get('pin', '')
    goals = data.get('goals')
    loop = data.get('loopToStart')
    level = data.get('level')
    start_pose = data.get('startPose')
    first = data.get('first', 0)

    def point(values, size):
        return (isinstance(values, list) and len(values) == size
                and all(type(v) in (float, int) and math.isfinite(v) for v in values))

    if (not isinstance(owner, str) or not re.fullmatch(r'[a-z0-9]{8,12}', owner)
            or not isinstance(pin, str) or len(pin) > 48
            or type(loop) is not bool or type(level) is not int or level not in (0, 1, 2)
            or not isinstance(goals, list) or not 1 <= len(goals) <= 24
            or not all(point(goal, 2) for goal in goals)
            or (start_pose is not None and not point(start_pose, 3))
            or type(first) is not int or not 0 <= first < len(goals) + int(loop and start_pose is not None)):
        raise ValueError
    return {'id': owner, 'pin': pin, 'goals': goals, 'loopToStart': loop,
            'level': level, 'startPose': start_pose, 'first': first}


class RouteService:
    def __init__(self, root, lock, settled_read=None, scan_read=None):
        self.root = root
        self.settled_read = settled_read
        self.scan_read = scan_read
        self.home_reference = None
        self.control_path = None
        self.decision_slot = None
        self.arm_session = None
        self.battery_target = None
        self.lock = lock
        self.proc = None
        self.occupancy = None  # Replace-only worker snapshot, never part of public status.
        self.instance = secrets.token_hex(16)
        self.standby = None
        self.token = ''
        self.owner = ''
        self.pin = ''
        self.cancelled = False
        self.state = {'running': False, 'reason': '', 'routeId': '', 'goals': [], 'legs': [],
                      'nextGoal': 0, 'loopToStart': False, 'startPose': None}
        self.events = deque(maxlen=120)
        self.recent_samples = deque(maxlen=8)
        self.last_sample = -math.inf

    def grid_packet(self, revision, tile, raw, ticket):
        """Validated dashboard snapshot, before the display palette and Y flip."""
        if (ticket is None or not revision or not tile or not raw or raw['id'] != revision
                or any(raw[k] != tile[k] for k in ('width', 'height', 'origin', 'resolution'))
                or len(raw['raw_cells']) != tile['width'] * tile['height']):
            raise ValueError('Grid and map do not match')
        header = {k: tile[k] for k in ('width', 'height', 'origin', 'resolution')}
        header.update(version=1, instance=self.instance, id=revision, ticket=ticket)
        # Reuse the exact zlib stream decoded by map_image. The bridge limits
        # its entire JSON request to 2 MB. Cover the metadata and cells together.
        if len(raw['cells']) > 2_000_000:
            raise ValueError('Grid payload too large')
        packet = (json.dumps(header, allow_nan=False, separators=(',', ':')).encode('ascii')
                  + b'\n' + b64decode(raw['cells'], validate=True))
        return zlib.crc32(packet).to_bytes(4, 'big') + packet

    def _spawn(self, *args):
        node = shutil.which('node') or str(Path.home() / '.local/bin/node')
        env = dict(os.environ)
        env.pop('BOTBOX_DECISION_FD', None)
        descriptors = ()
        if self.control_path:
            env['BOTBOX_CONTROL_SOCKET'] = str(self.control_path)
            if self.decision_slot:
                descriptors = (self.decision_slot.reader,)
                env['BOTBOX_DECISION_FD'] = str(descriptors[0])
        return subprocess.Popen([node, str(self.root / 'route_runner.js'), *args], cwd=self.root,
                                env=env, pass_fds=descriptors,
                                stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True,
                                encoding='utf-8', bufsize=1)

    def prepare_voice(self):
        """One idle runtime. No operator, lease, credentials, goals or sensor history."""
        with self.lock:
            if self.proc is None and self.standby is None:
                try:
                    self.standby = self._spawn('--standby')
                except OSError:
                    pass  # Start normally on demand.

    def discard_standby(self):
        with self.lock:
            proc, self.standby = self.standby, None
            if proc is not None:
                # EOF ends the idle reader. Keep waits off the drive lock.
                proc.stdin.close()
                proc.stdout.close()
                threading.Thread(target=self.reap_stopped, args=(proc,), daemon=True).start()

    def status(self):
        with self.lock:
            return {**self.state, 'events': list(self.events)}

    @staticmethod
    def write_event(entry):
        if entry is not None:
            prefix, item = entry
            print(prefix + json.dumps(item, ensure_ascii=False), flush=True)

    def event(self):
        """Capture the transition under the drive lock, without writing to stdout."""
        item = {k: self.state.get(k) for k in ('routeId', 'running', 'reason', 'nextGoal', 'motion')}
        transitioned = not self.events or any(self.events[-1].get(k) != v for k, v in item.items())
        now = time.monotonic()
        sample_due = self.state['running'] and 'velocity' in self.state and now - self.last_sample >= .5
        if not transitioned and not sample_due:
            return
        item['time_ms'] = round(time.time() * 1000)
        item.update({k: self.state[k] for k in DIAGNOSTIC_FIELDS if k in self.state})
        if sample_due:
            self.last_sample = now
            self.recent_samples.append(item.copy())
        if not transitioned:
            return 'Waypoint sample ', item
        if not self.state['running']:
            item['recentSamples'] = list(self.recent_samples)
        self.events.append(item)
        return 'Waypoint ', item

    def valid_command(self, token, controller, moving):
        return (self.proc is not None and self.token and controller == self.owner
                and secrets.compare_digest(token.encode(), self.token.encode())
                and (not moving or (self.state['running'] and not self.cancelled)))

    def start(self, data, botdrive, *, voice_move=None, battery_target=None):
        started_ms = round(time.time() * 1000)
        data = validate_start(data)
        # This comes from the local voice lease only. HTTP request fields
        # cannot opt into temporary route semantics or inject an arm epoch.
        if voice_move is not None:
            ticket, arm = voice_move
            if (type(ticket) is not int or ticket < 0 or not isinstance(arm, str) or not arm
                    or data['level'] != 0 or data['first'] != 0 or data['loopToStart']
                    or len(data['goals']) != 1 or data['startPose'] is None
                    or not .30479 <= math.dist(data['startPose'][:2], data['goals'][0]) <= 3.04801):
                return 409, {'error': 'Invalid voice movement'}
            data.update(voiceMove=True, voiceTicket=ticket, voiceArm=arm,
                        voiceIssuedMs=started_ms)
        with self.lock:
            if self.proc is not None:
                return 409, {'error': 'A route is already active or stopping'}
            code, drive = botdrive('/status')
            if code != 200:
                return code, drive
            if (drive.get('battery') or {}).get('locked'):
                return 409, {'error': 'Check battery before starting a route'}
            if (not drive.get('online') or not drive.get('armed') or drive.get('estop')
                    or drive.get('fault') or drive.get('level') != data['level']):
                return 409, {'error': 'Arm the drive and select the requested speed first'}
            owner = drive.get('driver')
            if owner and owner != 'web:' + data['id']:
                return 409, {'error': 'Another controller has the drive'}
            # This validates the configured drive PIN without arming or moving the robot.
            code, drive = botdrive('/cmd', {'id': data['id'], 'pin': data['pin'], 'v': 0, 'w': 0})
            if code != 200:
                return code, drive
            if (not drive.get('armed') or drive.get('estop') or drive.get('fault')
                    or (drive.get('battery') or {}).get('locked')
                    or not drive.get('online') or drive.get('level') != data['level']
                    or drive.get('driver') not in (None, '', 'web:' + data['id'])):
                return 409, {'error': 'Drive state changed before route start'}
            if self.standby is not None and self.standby.poll() is not None:
                self.discard_standby()
            data.update(startedMs=started_ms, standby=self.standby is not None, instance=self.instance)
            try:
                proc = self.standby or self._spawn()
                self.standby = None
            except OSError:
                return 503, {'error': 'Onboard waypoint runtime unavailable'}
            self.occupancy = None
            self.proc = proc
            self.owner = data['id']
            self.pin = data['pin']
            self.arm_session = drive.get('web_arm_session')
            # Private Pi input only. validate_start strips any client-supplied
            # diversion fields. Voice, Follow and idle never receive a target.
            self.battery_target = None
            if (battery_target and voice_move is None and data['level'] == 0
                    and self.arm_session and self.control_path):
                self.battery_target = battery_target
                data['batteryTarget'] = battery_target
            self.token = secrets.token_hex(24)
            self.cancelled = False
            self.state = {k: data[k] for k in ('goals', 'level', 'loopToStart', 'startPose')}
            if voice_move is not None:
                self.state['voiceMove'] = True
            self.state.update(routeId=secrets.token_hex(8), running=True, reason='Planning route',
                              nextGoal=data['first'], legs=[])
            self.events.clear()
            self.recent_samples.clear()
            self.last_sample = -math.inf
            self.home_reference = None
            if self.scan_read and data['loopToStart'] and data['first'] == 0:
                try:
                    self.home_reference = self.scan_read(None)
                except Exception as exc:
                    print('Waypoint start view unavailable', type(exc).__name__, flush=True)
            self.write_event(self.event())
            threading.Thread(target=self.monitor, args=(proc,), daemon=True).start()
            try:
                proc.stdin.write(json.dumps({**data, 'action': 'start', 'routeToken': self.token}) + '\n')
                proc.stdin.flush()
            except (OSError, ValueError):
                self.stop('Waypoint runtime failed to start')
                return 503, {'error': self.state['reason']}
            return 200, self.status()

    def operator_stop(self, botdrive):
        with self.lock:
            if self.proc is None or not self.state['running']:
                return 200, self.status()
            self.stop('Route stopped by operator', block_zero=True)
            code, result = botdrive('/cmd', {'id': self.owner, 'pin': self.pin, 'v': 0, 'w': 0})
            if code != 200:
                return code, {'error': 'Route cancelled. Motor stop could not be confirmed.'}
            return 200, self.status()

    def stop(self, reason, *, block_zero=False):
        with self.lock:
            self.occupancy = None
            proc = self.proc
            if proc is not None:
                # After a manual takeover even a late zero from the route could override the arrows.
                if block_zero:
                    self.token = ''
                if not self.cancelled:
                    self.cancelled = True
                    self.state.update(running=False, reason=reason, motion='stopped', velocity=[0, 0])
                    self.write_event(self.event())
                    try:
                        proc.stdin.write(json.dumps({'action': 'stop', 'reason': reason}) + '\n')
                        proc.stdin.flush()
                    except (OSError, ValueError):
                        pass
                    threading.Thread(target=self.reap_stopped, args=(proc,), daemon=True).start()
            return self.status()

    @staticmethod
    def reap_stopped(proc):
        try:
            proc.wait(timeout=1.2)
        except subprocess.TimeoutExpired:
            proc.kill()
            proc.wait()

    def settled_check(self, route_id, ticket):
        # Read-only observation after the runner releases its lease. Never
        # resume the controller or change the recorded completion decision.
        with self.lock:
            if self.proc or self.state.get('routeId') != route_id or self.cancelled:
                return
            arrival = self.state
            reference = self.home_reference
        packet = self.settled_read(ticket)
        if not packet:
            return
        pose,odom = packet.get('pose'),packet.get('odom_pose')
        home,first,wheel = (arrival.get(k) for k in ('startPose','pose','odomPose'))

        def valid_pose(v):
            return (isinstance(v, (tuple, list)) and len(v) == 3
                    and all(type(x) in (float, int) and math.isfinite(x) for x in v))

        if not all(map(valid_pose, (home, first, wheel, pose, odom))):
            return
        values = dict(routeId=route_id, time_ms=round(time.time()*1000),
                      arrivalCm=round(100*math.dist(first[:2],home[:2]),2),
                      settledCm=round(100*math.dist(pose[:2],home[:2]),2),
                      settledDeg=round(math.degrees(abs(math.remainder(pose[2]-home[2], math.tau))),2),
                      odomChangeCm=round(100*math.dist(wheel[:2],odom[:2]),2),
                      odomChangeDeg=round(math.degrees(abs(math.remainder(odom[2]-wheel[2],math.tau))),2))
        if self.scan_read:
            # Only this delayed observer fits points, outside both controller locks.
            check = dict(state='inconclusive', reason='Wheels moved after arrival')
            if values['odomChangeCm'] <= .5 and values['odomChangeDeg'] <= .6:
                try:
                    check = compare_home(reference, self.scan_read(ticket), ticket, home, pose)
                except Exception as exc:
                    check = dict(state='inconclusive', reason='View unavailable', error=type(exc).__name__)
            with self.lock:
                if self.state is not arrival or self.proc or self.cancelled:
                    return
                current = self.settled_read(ticket)
                if not current or not valid_pose(current.get('odom_pose')) or not valid_pose(current.get('pose')):
                    return
                # Reciprocal fits happen off-lock. Never affirm a pose that
                # changed materially during the comparison.
                if (math.dist(current['odom_pose'][:2], wheel[:2]) > .005
                        or abs(math.remainder(current['odom_pose'][2]-wheel[2], math.tau)) > math.radians(.6)
                        or math.dist(current['pose'][:2], pose[:2]) > .015
                        or abs(math.remainder(current['pose'][2]-pose[2], math.tau)) > math.radians(1)):
                    check = dict(state='inconclusive', reason='Position changed during verification')
                values['homeCheck'] = self.state['homeCheck'] = {
                    **check, 'arrivalCm': values['arrivalCm'], 'settledCm': values['settledCm'],
                    'settledDeg': values['settledDeg']}
        print('Waypoint settled ' + json.dumps(values),flush=True)

    def monitor(self, proc):
        # The first report follows creation of the planner thread. Adjust
        # only the child main thread, outside the drive lock. It remains
        # our unreaped child until this monitor exits or Stop takes over.
        first_report = True
        try:
            for line in proc.stdout:
                data = json.loads(line)
                if not isinstance(data, dict) or type(data.get('running')) is not bool:
                    raise ValueError('Invalid waypoint runtime status')
                if first_report and self.control_path and data['running']:
                    first_report = False
                    if proc is self.proc and not self.cancelled and proc.poll() is None:
                        if not self.state.get('voiceMove'):
                            isolate_route_helpers(proc.pid)
                        prefer_control_core(proc.pid)
                        shorten_control_slice(proc.pid)
                with self.lock:
                    if proc is not self.proc or self.cancelled:
                        continue
                    for k in ('goals', 'loopToStart', 'startPose', 'level', 'nextGoal', 'legs', 'reason',
                              'running', 'motion', 'batteryHome', *DIAGNOSTIC_FIELDS):
                        if k in data:
                            self.state[k] = data[k]
                    if not self.state['running']:
                        self.occupancy = None
                        self.state.update(motion='stopped', velocity=[0, 0])
                        if (self.settled_read and data.get('reason') == 'Returned to start'
                                and type(data.get('returnTicket')) is int):
                            timer = threading.Timer(4., self.settled_check,
                                                    (self.state['routeId'],data['returnTicket']))
                            timer.daemon = True
                            timer.start()
                    elif 'occupancy' in data:
                        frame = data['occupancy']
                        self.occupancy = frame if isinstance(frame, dict) else None
                    entry = self.event()
                # A slow journal must not keep the motion or Stop handler
                # waiting for the monitor to format and flush a status line.
                self.write_event(entry)
        except (OSError, ValueError):
            with self.lock:
                if proc is self.proc:
                    self.stop('Invalid waypoint runtime status')
        finally:
            proc.stdout.close()
            proc.stdin.close()
            proc.wait()
            with self.lock:
                if self.proc is proc:
                    self.occupancy = None
                    if self.state['running']:
                        self.state.update(running=False, reason='Waypoint runtime exited', motion='stopped', velocity=[0, 0])
                        self.write_event(self.event())
                    self.proc = None
                    self.token = self.owner = self.pin = ''
                    self.arm_session = None
                    self.battery_target = None
