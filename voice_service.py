"""Onboard microphone sessions enabled and revoked by the dashboard operator."""
from __future__ import annotations

from collections import deque
from dataclasses import dataclass
import json
import math
import os
from pathlib import Path
import re
import secrets
import signal
import subprocess
import threading
import time
from typing import TYPE_CHECKING

from route_service import validate_start
from voice_detection import STOP_WORDS
if TYPE_CHECKING:
    from voice_wiggle import WakeWiggle
    from voice_spin import VoiceSpin


LEASE_SECONDS = 1.8
MOVE_COMMAND = re.compile(r'move ([1-9]|10) (forward|backward|left|right)')
MOVE_HEADING = {'forward': 0., 'backward': math.pi, 'left': math.pi/2, 'right': -math.pi/2}


def draft_key(data):
    owner, draft = data.get('id'), data.get('draftId')
    if (not isinstance(owner, str) or not re.fullmatch('[a-z0-9]{8,12}', owner)
            or not isinstance(draft, str) or not re.fullmatch('[0-9a-f]{16,64}', draft)):
        raise ValueError('Invalid voice draft')
    return owner, draft


@dataclass
class Session:
    key: tuple
    lease: str
    expires: float | None
    level: int | None
    pin: str
    route: dict | None
    map_ticket: int | None
    persistent: bool = False
    arm_session: str | None = None
    authorized_wake: bool = False
    confirmed: bool = False
    listener_ready: bool = False
    wake_ms: float | None = None
    wiggle: WakeWiggle | None = None
    spin: VoiceSpin | None = None
    spin_end_ms: float = -1
    move_ticket: int | None = None
    move_proc: subprocess.Popen | None = None
    spoken_route: subprocess.Popen | None = None
    proc: subprocess.Popen | None = None


    def expired(self, now):
        return self.expires is not None and now >= self.expires

    def accepts_token(self, token):
        return isinstance(token, str) and secrets.compare_digest(self.lease.encode(), token.encode())


class VoiceService:
    def __init__(self, root, lock, routes, motor, inputs, send, map_state, *, launch=None, clock=time.monotonic,
                 spin_inputs=None, move_inputs=None):
        self.root, self.lock, self.routes = root, lock, routes
        self.motor, self.inputs, self.send, self.map_state = motor, inputs, send, map_state
        self.clock = clock
        self.spin_inputs = spin_inputs
        self.move_inputs = move_inputs
        self.launch = launch or self.launch_listener
        self.session = None
        self.armed_credentials = None
        self.seen_armed = False
        self.retired = deque(maxlen=256)
        self.last_proc = None
        self.state = dict(state='off', reason='', phrase='', lastEvent='', eventId=0, levels=[-96, -96])

    def make_wiggle(self, allowed, send):
        from voice_wiggle import WakeWiggle
        return WakeWiggle(self.lock, allowed, self.inputs, send)

    def launch_listener(self):
        executable = self.root / '.voice-venv/bin/python'
        model = Path.home() / '.local/share/botbox-voice/vosk-model-small-en-us-0.15'
        # Let the listener resolve its capture profile on each new session.
        return subprocess.Popen([str(executable), '-u', str(self.root/'voice_listener.py'), '--model', str(model)],
                                stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, text=True, encoding='utf-8',
                                start_new_session=True, cwd=self.root,
                                env={**os.environ,'OPENBLAS_NUM_THREADS':'1','OMP_NUM_THREADS':'1'})

    def event(self, kind, reason):
        self.state.update(lastEvent=kind, reason=reason, eventId=self.state['eventId'] + 1)

    def status(self):
        with self.lock:
            s = self.session
            return {**self.state, 'enabled': s is not None,
                    'supportsVoiceArm': True, 'supportsOnboardVoice': True,
                    'supportsVoiceSpin': self.spin_inputs is not None,
                    'supportsVoiceMove': self.move_inputs is not None,
                    'persistent': bool(s and s.persistent and s.confirmed),
                    'driveAuthorized': bool(s and s.level is not None),
                    'routeSelected': bool(s and s.route is not None),
                    'expires_ms': round(time.time()*1000 + max(0, s.expires-self.clock())*1000) if s and s.expires is not None else 0}

    def armed(self, owner, pin):
        with self.lock:
            if self.armed_credentials and self.armed_credentials != (owner, pin):
                self.cancel('Drive controller changed')
            self.armed_credentials = (owner, pin)

    def arm_blocker(self, owner, drive, last_motion):
        """Called under the drive lock immediately before a voice-initiated /arm."""
        if self.routes.proc is not None:
            return 'Wait for the current route to finish'
        if self.session and self.session.key[0] != owner:
            return 'Another dashboard has the microphone enabled'
        if drive.get('driver') not in (None, '', 'web:' + owner):
            return 'Another controller owns the drive'
        if self.armed_credentials and self.armed_credentials[0] != owner:
            return 'Another dashboard owns the drive controls'
        if (drive.get('armed') or drive.get('web_arm_session')) and not self.armed_credentials:
            return 'Release the current drive controls first'
        if drive.get('level') not in (0, 1):
            return 'Select Slow or Medium before enabling voice control'
        stamp = drive.get('rpm_stamp_ms')
        if type(stamp) not in (int, float) or not 0 <= round(time.time()*1000) - stamp <= 750:
            return 'Waiting for fresh wheel speed'
        last, linear, yaw = last_motion
        if drive.get('rpm') != [0, 0] or ((linear or yaw) and self.clock() - last <= .5):
            return 'Park the robot before enabling voice control'
        return ''

    def authorized(self, s, drive):
        return (self.session is s and s.level is not None and self.armed_credentials == (s.key[0], s.pin)
                and (self.routes.proc is None or self.routes.proc is s.move_proc)
                and drive and drive.get('armed') and drive.get('online')
                and not drive.get('estop') and not drive.get('fault') and drive.get('level') == s.level
                and (s.arm_session is None or drive.get('web_arm_session') == s.arm_session)
                and drive.get('driver') in (None, '', 'web:' + s.key[0]))

    def prepare_route(self, s):
        # Only a confirmed listening session can keep a single idle runtime.
        # A consumed process exits with its route and is never reused.
        if (s.confirmed and s.listener_ready and s.level is not None and
                (s.route or (s.level == 0 and s.move_ticket is not None))):
            self.routes.prepare_voice()

    def watch(self, drive):
        with self.lock:
            armed = bool(drive and drive.get('armed') and drive.get('online') and not drive.get('fault') and not drive.get('estop'))
            if self.seen_armed and not armed:
                self.armed_credentials = None
            self.seen_armed = armed
            s = self.session
            if s and s.wake_ms is not None and self.clock()*1000-s.wake_ms >= 5000:
                self.clear_wake(s)
                if self.state['state']=='awake':
                    self.state['state']='listening'
                    self.event('timeout', 'Listening for Hey BotBox')
            if s and s.spoken_route is not None and s.spoken_route is not self.routes.proc:
                s.spoken_route = None
            if s and s.expired(self.clock()):
                self.cancel('Voice session expired')
            elif s and drive and drive.get('estop'):
                self.cancel('E-stop pressed', forget_arm=True)
            elif s and s.level is not None and not self.authorized(s, drive):
                self.cancel('Drive authorization changed')
            elif s and s.move_proc is not None:
                if self.map_state() != (s.move_ticket, False):
                    self.cancel('Position changed during voice move')
                elif self.routes.proc is None:
                    s.move_proc = None
                    # Discard any recognition queued while driving. Each
                    # subsequent action needs a new wake after the stop.
                    s.spin_end_ms = self.clock()*1000
                    self.state['state'] = 'listening'
                    self.event('command', self.routes.state.get('reason') or 'Voice move ended')
                    self.prepare_route(s)

    def enable(self, data):
        key = draft_key(data)
        wants_drive = data.get('driveAuthorized', False)
        persistent = data.get('persistent', False)
        pin, level = data.get('pin', ''), data.get('level')
        if type(wants_drive) is not bool or type(persistent) is not bool or not isinstance(pin, str) or len(pin) > 48:
            raise ValueError
        if wants_drive and (type(level) is not int or level not in (0, 1)):
            raise ValueError
        route = validate_start(data) if 'goals' in data else None
        ticket = data.get('mapTicket') if route else None
        if route and (not wants_drive or type(ticket) is not int or ticket < 0):
            raise ValueError
        with self.lock:
            if key in self.retired:
                return 409, {'error': 'Voice selection expired'}
            if self.session is not None:
                return 409, {'error': 'A microphone session is already active'}
            s = Session(key, secrets.token_hex(24), self.clock() + LEASE_SECONDS,
                        level if wants_drive else None, pin if wants_drive else '', route, ticket, persistent=persistent)
            if route and self.map_state() != (ticket, False):
                return 409, {'error': 'Map changed since the selected route'}
            self.session = s
            if wants_drive:
                code, drive = self.motor('/status')
                if code != 200 or not self.authorized(s, drive):
                    self.cancel('Arm web controls from this dashboard first')
                    return 409, {'error': self.state['reason']}
                s.arm_session = drive.get('web_arm_session')
                if self.move_inputs:
                    ticket, blocked = self.map_state()
                    if not blocked:
                        s.move_ticket = ticket
            self.state.update(state='starting', phrase='', levels=[-96, -96], recognition=None,
                              signal=None, audioGaps=0, accepted=0, rejected=0)
            self.event('starting', 'Opening onboard microphone')
            threading.Thread(target=self.listen, args=(s, self.last_proc), daemon=True).start()
            return 200, {**self.status(), 'lease': s.lease}

    def refresh(self, data):
        key = draft_key(data)
        token = data.get('lease')
        with self.lock:
            s = self.session
            if s and s.expired(self.clock()):
                self.cancel('Voice session expired')
            if self.session is None or self.session.key != key or not self.session.accepts_token(token):
                return 409, {'error': 'Voice session expired'}
            if not s.confirmed and s.persistent and s.level is not None:
                code, drive = self.motor('/status')
                if code != 200 or not self.authorized(s, drive):
                    self.cancel('Drive authorization changed')
                    return 409, {'error': self.state['reason']}
            first = not s.confirmed
            s.confirmed = True
            s.expires = None if s.persistent else self.clock() + LEASE_SECONDS
            if first:
                self.prepare_route(s)
            return 200, self.status()

    def disable(self, data):
        key = draft_key(data)
        with self.lock:
            s = self.session
            if s and s.key == key:
                if s.persistent and s.confirmed and not s.accepts_token(data.get('lease')):
                    return 403, {'error': 'Voice session ownership required'}
                self.cancel('Microphone disabled')
            elif key not in self.retired:
                self.retired.append(key)
            return 200, self.status()

    def cancel(self, reason, *, forget_arm=False, error=False):
        with self.lock:
            if forget_arm:
                self.armed_credentials = None
            s = self.session
            if s is None:
                return
            self.session = None
            if s.listener_ready:
                self.routes.discard_standby()
            self.retired.append(s.key)
            if s.spin:
                s.spin.cancel()
            if s.wiggle:
                s.wiggle.cancel()
            if s.move_proc is not None and self.routes.proc is s.move_proc:
                self.routes.stop(reason, block_zero=forget_arm or reason == 'Manual control')
            s.move_proc = None
            s.route = None
            s.pin = ''
            self.state.update(state='error' if error else 'off', levels=[-96, -96])
            self.event('error' if error else 'disabled', reason)
            if s.proc:
                self.signal_group(s.proc, signal.SIGTERM)
                threading.Thread(target=self.reap, args=(s.proc,), daemon=True).start()

    @staticmethod
    def signal_group(proc, sig):
        try:
            if proc.poll() is None:
                os.killpg(proc.pid, sig)
        except ProcessLookupError:
            pass

    @classmethod
    def reap(cls, proc):
        try:
            proc.wait(timeout=.5)
        except subprocess.TimeoutExpired:
            cls.signal_group(proc, signal.SIGKILL)
            proc.wait()

    def listen(self, s, previous):
        try:
            if previous:
                self.reap(previous)
            with self.lock:
                if self.session is not s:
                    return
                s.proc = self.last_proc = self.launch()
            with s.proc.stdout as output:
                for line in output:
                    data = json.loads(line)
                    if not isinstance(data, dict):
                        raise ValueError
                    self.handle(s, data, background=True)
        except (OSError, ValueError):
            with self.lock:
                if self.session is s:
                    self.cancel('Onboard microphone or speech model unavailable', error=True)
        finally:
            with self.lock:
                if self.session is s:
                    self.cancel('Microphone listener disconnected', error=True)

    @staticmethod
    def clear_wake(s):
        s.wake_ms = None
        s.authorized_wake = False
        if s.wiggle:
            s.wiggle.cancel()
            s.wiggle = None

    def interrupt(self, s, text):
        """Revoke this listener's wake and stop only work owned by it."""
        self.clear_wake(s)
        s.spin_end_ms = self.clock()*1000
        self.state['phrase'] = text
        if s.spin:
            s.spin.cancel()
            self.event('cancel', 'Stopping turn')
        elif self.routes.proc is not None and (
                self.routes.proc is s.move_proc or self.routes.proc is s.spoken_route):
            code, reply = self.routes.operator_stop(self.motor)
            self.event('cancel', 'Voice route cancelled' if code == 200 else
                       reply.get('error', 'Check drive stop'))
        else:
            self.state['state'] = 'listening'
            self.event('cancel', 'Voice command cancelled')

    def handle(self, s, data, *, background=False):
        kind = data.get('event')
        wiggle = None
        with self.lock:
            if self.session is not s:
                return
            now = self.clock()
            if s.expired(now):
                self.cancel('Voice session expired')
                return
            if kind == 'error':
                self.cancel(str(data.get('message') or 'Microphone unavailable')[:160], error=True)
                return
            if kind=='recognition':
                counter = 'accepted' if data.get('accepted') else 'rejected'
                self.state[counter] = self.state.get(counter,0)+1
                self.state['recognition'] = {k:data[k] for k in (
                    'confidence','accepted','keyword','earlyStop','endpointMs','noiseDb','endpoint')
                    if k in data}
                return
            if kind=='signal':
                self.state['signal'] = {k:data.get(k) for k in ('noiseDb','peakDb','clipping')}
                return
            if kind=='audio_gap':
                self.state['audioGaps'] = self.state.get('audioGaps',0)+1
                self.clear_wake(s)
                if self.state['state']=='awake':
                    self.state['state']='listening'
                    self.event('timeout','Audio interrupted · say Hey BotBox again')
                return
            if kind=='interrupt' or (kind=='heard' and not data.get('interrupt')
                                     and isinstance(data.get('text'),str) and data['text'] in STOP_WORDS):
                self.interrupt(s, data.get('text','stop'))
                return
            if kind=='heard' and data.get('interrupt'):
                return
            if (s.spin or s.move_proc is not None or s.spoken_route is not None) and kind != 'levels':
                return
            if kind == 'ready':
                s.listener_ready = True
                self.prepare_route(s)
                self.state['state'] = 'listening'
                self.event('ready', 'Listening for Hey BotBox')
            elif kind == 'levels':
                levels = [data.get('left_dbfs'), data.get('right_dbfs')]
                if all(type(v) in (int, float) and math.isfinite(v) for v in levels):
                    self.state['levels'] = [min(0, max(-96, v)) for v in levels]
            elif kind == 'heard':
                self.state['phrase'] = str(data.get('text', ''))[:160]
                note = data.get('reason') if data.get('accepted') is False else None
                if data.get('accepted') is False:
                    self.clear_wake(s)
                    self.state['state'] = 'listening'
                    if isinstance(note,str) and note.startswith('Unclear'):
                        note += ' · repeat from Hey BotBox'
                self.event('heard', note[:160] if isinstance(note, str) and note else self.state['reason'])
            elif kind == 'timeout':
                self.clear_wake(s)
                self.state['state'] = 'listening'
                self.event('timeout', 'Listening for Hey BotBox')
            elif kind in ('wake', 'command'):
                stamp = data.get('monotonic_ms')
                if type(stamp) not in (int, float) or not -1 <= now*1000-stamp <= 1500:
                    return
                if stamp <= s.spin_end_ms:
                    return
                if kind == 'wake':
                    self.clear_wake(s)
                    s.wake_ms = stamp
                    s.authorized_wake = s.confirmed and s.level is not None
                    self.state['state'] = 'awake'
                    self.event('wake', 'Heard Hey BotBox')
                    if s.confirmed and s.level is not None and not data.get('inline'):
                        def allowed():
                            if self.session is not s or s.wiggle is not wiggle or not s.confirmed or s.expired(self.clock()):
                                return False
                            code, drive = self.motor('/status')
                            return code == 200 and self.authorized(s, drive)
                        def send(v, w):
                            if (v or w) and (self.session is not s or not s.confirmed or s.expired(self.clock())):
                                return 409, {'error': 'Voice session expired'}
                            return self.send({'id': s.key[0], 'pin': s.pin, 'v': v, 'w': w})
                        s.wiggle = wiggle = self.make_wiggle(allowed, send)
                elif s.wake_ms is not None and 0 <= stamp-s.wake_ms < 5000:
                    self.command(s, data.get('command'))
        if wiggle:
            def acknowledge():
                try:
                    reason = wiggle.run()
                except Exception:
                    reason = 'Wake acknowledgement interrupted'
                with self.lock:
                    if self.session is s and s.wiggle is wiggle:
                        s.wiggle = None
                        if s.wake_ms is not None:
                            self.event('wake', reason)
            if background:
                # The microphone reader must remain available to process Stop.
                threading.Thread(target=acknowledge,name='voice-ack',daemon=True).start()
            else:
                acknowledge()

    def command(self, s, command):
        s.wake_ms = None
        if s.wiggle:
            s.wiggle.cancel()
            s.wiggle = None
        self.state['state'] = 'listening'
        if command == 'cancel':
            self.event('cancel', 'Voice command cancelled')
            return
        movement = MOVE_COMMAND.fullmatch(command) if isinstance(command, str) else None
        if movement:
            self.start_move(s, int(movement[1]), movement[2])
            return
        if command == 'spin_around':
            if not s.authorized_wake or not s.confirmed or s.level is None or not self.spin_inputs:
                self.event('command', 'Enable voice control to spin')
                return
            self.start_spin(s)
            return
        if command != 'go_to_waypoint':
            return
        if not s.authorized_wake or not s.confirmed or not s.route or s.level is None:
            self.event('command', 'Heard go to waypoint · select a route and arm web controls')
            return
        route, s.route = s.route, None
        code, drive = self.motor('/status')
        if self.map_state() != (s.map_ticket, False):
            reason = 'Map changed since the selected route'
        elif code == 200 and not s.expired(self.clock()) and self.authorized(s, drive):
            code, reply = self.routes.start(route, self.motor)
            if code == 200:
                s.spoken_route = self.routes.proc
            reason = 'Started selected waypoint route' if code == 200 else reply.get('error', 'Route unavailable')
        else:
            reason = 'Drive authorization expired'
        s.level = None
        if s.listener_ready:
            self.routes.discard_standby()
        s.pin = ''
        self.event('command', reason)

    def start_move(self, s, feet, direction):
        """One temporary waypoint in the confirmed robot frame. Never arm or change speed."""
        from map_library import NeedsSeed, valid_pose
        if not (self.move_inputs and s.authorized_wake and s.confirmed and s.arm_session
                and s.level is not None and self.session is s and not s.expired(self.clock())):
            self.event('command', 'Enable voice control to move')
            return
        if s.level != 0:
            self.event('command', 'Select Slow and enable voice control for distance commands')
            return
        if (s.move_proc is not None or s.spin or self.routes.proc is not None
                or s.move_ticket is None or self.map_state() != (s.move_ticket, False)):
            self.event('command', 'Check map position and drive availability')
            return
        try:
            data, (grid_id, tile), _ = self.move_inputs()
            m, scan = data['mapping'], data['lidar']
            pose = m.get('pose')
            now = time.time()*1000
            if (not tile or not grid_id or grid_id != m.get('id') or not valid_pose(pose)
                    or m['reset'].get('pending') or m['reset'].get('ticket') != s.move_ticket
                    or not m.get('wheels_online') or not data['ros'].get('online')
                    or not scan.get('id') or not -30 <= now - scan['stamp']*1000 <= 450
                    or not all(-100 <= now - m[k] <= 450 for k in ('pose_stamp_ms', 'pose_received_ms'))):
                raise NeedsSeed('Wait for a fresh verified position and LiDAR')
        except NeedsSeed as exc:
            self.event('command', str(exc))
            return
        except (KeyError, TypeError, ValueError, OverflowError):
            self.event('command', 'Waiting for position and sensors')
            return
        heading = pose[2] + MOVE_HEADING[direction]
        distance = feet * .3048
        goal = [pose[0] + distance*math.cos(heading), pose[1] + distance*math.sin(heading)]
        request = dict(id=s.key[0], pin=s.pin, level=0, first=0, goals=[goal],
                       loopToStart=False, startPose=list(pose))

        def guarded_motor(*args):
            code, drive = self.motor(*args)
            # A zero-speed PIN probe cannot claim an idle motor. Botdrive
            # returns mine=False in that case, even when authorized and parked.
            idle_probe = (args[0] == '/cmd' and len(args) == 2 and not drive.get('driver')
                          and args[1].get('v') == 0 and args[1].get('w') == 0)
            if (code != 200 or s.expired(self.clock()) or not self.authorized(s, drive)
                    or drive.get('follow_active') or (drive.get('mine') is False and not idle_probe)
                    or self.map_state() != (s.move_ticket, False)):
                return 409, {'error': 'Voice drive authorization or position changed'}
            stamp = drive.get('rpm_stamp_ms')
            if (drive.get('rpm') != [0, 0] or type(stamp) not in (int, float)
                    or not 0 <= round(time.time()*1000) - stamp <= 750):
                return 409, {'error': 'Park and wait for fresh wheel speeds'}
            return code, drive

        code, reply = self.routes.start(request, guarded_motor, voice_move=(s.move_ticket, s.arm_session))
        if code != 200:
            self.event('command', reply.get('error', 'Voice move unavailable'))
            return
        s.move_proc = self.routes.proc
        self.state['state'] = 'moving'
        self.event('command', f'Checking {feet} ft {direction}')

    def start_spin(self, s):
        from voice_spin import VoiceSpin
        ticket, blocked = self.map_state()
        if blocked or not s.arm_session or s.spin:
            self.event('command', 'Check map and web drive authorization')
            return

        def allowed():
            return (self.session is s and s.confirmed and not s.expired(self.clock())
                    and self.map_state() == (ticket, False) and s.spin is task)

        def status():
            if not allowed():
                return None
            code, drive = self.motor('/status')
            return drive if code == 200 and self.authorized(s, drive) else None

        def send(w):
            if w and not allowed():
                return 409, {}
            return self.send({'id': s.key[0], 'pin': s.pin, 'v': 0, 'w': w})

        def report(message):
            self.state['reason'] = message

        def run():
            try:
                reason = task.run()
            except Exception:
                reason = 'Turn interrupted. Check drive status.'
            with self.lock:
                if self.session is s and s.spin is task:
                    s.spin = None
                    s.spin_end_ms = self.clock() * 1000
                    self.state['state'] = 'listening'
                    self.event('command', reason)
                    print('Voice turn:', reason, flush=True)

        task = VoiceSpin(self.lock, status, self.spin_inputs, send, report, s.level)
        s.spin = task
        self.state['state'] = 'spinning'
        self.event('command', 'Checking turning space')
        threading.Thread(target=run, name='voice-spin', daemon=True).start()
