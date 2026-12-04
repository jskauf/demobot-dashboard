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
if TYPE_CHECKING:
    from voice_wiggle import WakeWiggle


LEASE_SECONDS = 1.8
MIC_DEVICE = 'plughw:CARD=sndrpigooglevoi,DEV=0'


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
    wake_ms: float | None = None
    wiggle: WakeWiggle | None = None
    proc: subprocess.Popen | None = None


    def expired(self, now):
        return self.expires is not None and now >= self.expires

    def accepts_token(self, token):
        return isinstance(token, str) and secrets.compare_digest(self.lease.encode(), token.encode())


class VoiceService:
    def __init__(self, root, lock, routes, motor, inputs, send, map_state, *, launch=None, clock=time.monotonic):
        self.root, self.lock, self.routes = root, lock, routes
        self.motor, self.inputs, self.send, self.map_state = motor, inputs, send, map_state
        self.clock = clock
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
        return subprocess.Popen([str(executable), '-u', str(self.root/'voice_listener.py'), '--device', MIC_DEVICE,
                                 '--model', str(model), '--rate', '48000', '--channels', '2'],
                                stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, text=True, encoding='utf-8',
                                start_new_session=True, cwd=self.root)

    def event(self, kind, reason):
        self.state.update(lastEvent=kind, reason=reason, eventId=self.state['eventId'] + 1)

    def status(self):
        with self.lock:
            s = self.session
            return {**self.state, 'enabled': s is not None,
                    'supportsVoiceArm': True, 'supportsOnboardVoice': True,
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
                and self.routes.proc is None and drive and drive.get('armed') and drive.get('online')
                and not drive.get('estop') and not drive.get('fault') and drive.get('level') == s.level
                and (s.arm_session is None or drive.get('web_arm_session') == s.arm_session)
                and drive.get('driver') in (None, '', 'web:' + s.key[0]))

    def watch(self, drive):
        with self.lock:
            armed = bool(drive and drive.get('armed') and drive.get('online') and not drive.get('fault') and not drive.get('estop'))
            if self.seen_armed and not armed:
                self.armed_credentials = None
            self.seen_armed = armed
            s = self.session
            if s and s.expired(self.clock()):
                self.cancel('Voice session expired')
            elif s and drive and drive.get('estop'):
                self.cancel('E-stop pressed', forget_arm=True)
            elif s and s.level is not None and not self.authorized(s, drive):
                self.cancel('Drive authorization changed')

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
            self.state.update(state='starting', phrase='', levels=[-96, -96])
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
            s.confirmed = True
            s.expires = None if s.persistent else self.clock() + LEASE_SECONDS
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
            self.retired.append(s.key)
            if s.wiggle:
                s.wiggle.cancel()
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
                    self.handle(s, data)
        except (OSError, ValueError):
            with self.lock:
                if self.session is s:
                    self.cancel('Onboard microphone or speech model unavailable', error=True)
        finally:
            with self.lock:
                if self.session is s:
                    self.cancel('Microphone listener disconnected', error=True)

    def handle(self, s, data):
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
            if kind == 'ready':
                self.state['state'] = 'listening'
                self.event('ready', 'Listening for Hey BotBox')
            elif kind == 'levels':
                levels = [data.get('left_dbfs'), data.get('right_dbfs')]
                if all(type(v) in (int, float) and math.isfinite(v) for v in levels):
                    self.state['levels'] = [min(0, max(-96, v)) for v in levels]
            elif kind == 'heard':
                self.state['phrase'] = str(data.get('text', ''))[:160]
                note = data.get('reason') if data.get('accepted') is False else None
                self.event('heard', note[:160] if isinstance(note, str) and note else self.state['reason'])
            elif kind == 'timeout':
                s.wake_ms = None
                self.state['state'] = 'listening'
                self.event('timeout', 'Listening for Hey BotBox')
            elif kind in ('wake', 'command'):
                stamp = data.get('monotonic_ms')
                if type(stamp) not in (int, float) or not -1 <= now*1000-stamp <= 1500:
                    return
                if kind == 'wake':
                    s.wake_ms = stamp
                    s.authorized_wake = s.confirmed and s.level is not None
                    self.state['state'] = 'awake'
                    self.event('wake', 'Heard Hey BotBox')
                    if s.confirmed and s.level is not None:
                        def allowed():
                            if self.session is not s or not s.confirmed or s.expired(self.clock()):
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
            reason = wiggle.run()
            with self.lock:
                if self.session is s and s.wiggle is wiggle:
                    self.event('wake', reason)

    def command(self, s, command):
        s.wake_ms = None
        self.state['state'] = 'listening'
        if command == 'cancel':
            if s.wiggle:
                s.wiggle.cancel()
            self.event('cancel', 'Voice command cancelled')
            return
        if command != 'go_to_waypoint':
            return
        if not s.authorized_wake or not s.confirmed or not s.route or s.level is None:
            self.event('command', 'Heard go to waypoint · select a route and arm web controls')
            return
        route, s.route = s.route, None
        if s.wiggle:
            s.wiggle.cancel()
        code, drive = self.motor('/status')
        if self.map_state() != (s.map_ticket, False):
            reason = 'Map changed since the selected route'
        elif code == 200 and not s.expired(self.clock()) and self.authorized(s, drive):
            code, reply = self.routes.start(route, self.motor)
            reason = 'Started selected waypoint route' if code == 200 else reply.get('error', 'Route unavailable')
        else:
            reason = 'Drive authorization expired'
        s.level = None
        s.pin = ''
        self.event('command', reason)
