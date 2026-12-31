"""One-way diversion of a live Slow waypoint lease. Never arm or create a route."""
import math
import time


def home_target(d):
    """Pin the dashboard Home at web route start. Never trust a requested goal."""
    pose = d.sample('map_pose', .35)[1] or {}
    home = pose.get('home')
    ticket = d.map_reset['ticket']
    if (not d.map_library.active_id or d.map_library.blocked or d.map_library.wall_conflict
            or d.map_reset['pending'] or pose.get('home_ticket') != ticket
            or not isinstance(home, (tuple, list)) or len(home) != 2
            or not all(type(x) in (float, int) and math.isfinite(x) for x in home)):
        return None
    return dict(home=list(home), ticket=ticket, floor=d.map_library.active_id)


class BatteryGuard:
    """Called under drive_lock by the Pi supervisor, independently of every viewer."""

    def __init__(self):
        self.trip = None
        self.started = 0.
        self.last_stop = -math.inf
        self.note = ''
        self.previous = None

    def report(self, drive):
        # A missing packet cannot be interpreted as a healthy battery.
        b = (drive or {}).get('battery')
        if not b:
            return None
        state = b.get('state')
        returning = self.trip is not None and state == 'reserve'
        if returning:
            message = 'Returning Home on battery reserve. Stop cancels the return.'
        elif state == 'critical':
            message = 'Critical voltage. Drive disabled. Recharge before driving.'
        elif state == 'reserve':
            message = self.note or 'Battery reserve. Recharge before driving.'
        elif state in ('unknown', 'stale'):
            message = 'Waiting for a fresh motor voltage sample.'
        elif b.get('locked'):
            message = 'Checking low voltage. Arming paused.'
        elif state == 'low':
            message = 'Low battery. Finish up and recharge soon.'
        else:
            message = 'Voltage measured at the motor controller.'
        return dict(b, returning=returning, message=message)

    def _eligible(self, d, status, target):
        route, lib = d.routes, d.map_library
        position = lib.position_status or {}
        return (target is not None and route.proc is not None and route.state.get('running')
                and not route.cancelled and not route.state.get('voiceMove')
                and route.arm_session and route.arm_session == status.get('web_arm_session')
                and status.get('driver') in (None, '', 'web:' + route.owner)
                and route.state.get('level') == status.get('level') == 0
                and status.get('online') and status.get('armed')
                and not (status.get('estop') or status.get('fault') or status.get('follow_active')
                         or d.sweep.key or d.follow.session or d.voice.session or d.sonar_stops
                         or d.stop_event.is_set())
                and d.scan_speed_ok and abs(d.drive_turn_gain - .6) <= 1e-6
                and home_target(d) == target and d.floor_trusted()
                and (position.get('state') == 'agree' or
                     (position.get('state') == 'uncertain' and position.get('stationarySupport')))
                and -.02 <= time.time() - (position.get('stamp') or 0) <= 1.25)

    def _stop(self, d, status, reason, now):
        # A terminal route, a cancelled return and a blocked approach all stay
        # stopped. Stop is allowed even if the motor owner already expired.
        self.trip = None
        self.note = reason
        if d.routes.state.get('running'):
            d.routes.stop(reason, block_zero=True)
        d.voice.cancel(reason, forget_arm=True)
        d.follow.stop(reason)
        if d.sweep.key:
            d.sweep.cancel()
        d.sprayer.stop()
        if (status is None or status.get('armed')) and now - self.last_stop >= .3:
            self.last_stop = now
            code, result = d.botdrive('/stop', {})
            if code != 200 or result.get('armed') or result.get('rpm') != [0, 0]:
                self.note = 'Battery stop unconfirmed. Check BotBox.'
                print(self.note, flush=True)

    def watch(self, d, status):
        now = time.monotonic()
        b = (status or {}).get('battery') or {}
        state = b.get('state')
        if state != self.previous:
            if state:
                print('Battery', state, b.get('volts'), 'V', flush=True)
            self.previous = state
        if self.trip is None and state not in ('reserve', 'critical', 'stale'):
            self.note = ''
            return
        route = d.routes
        if self.trip is None and not (status.get('armed') or route.state.get('running') or d.follow.session
                                      or d.voice.session or d.sweep.key):
            return
        target = route.battery_target
        reason = 'Battery reserve · recharge before driving'
        if state != 'reserve':
            reason = 'Critical battery' if state == 'critical' else 'Battery data unavailable'
        elif self.trip is not None and route.state.get('reason') == 'Arrived home' and not route.state.get('running'):
            reason = 'Arrived Home on reserve. Recharge before driving.'
        elif b.get('auto_return') is True and self._eligible(d, status, target):
            if self.trip is None:
                # Don't set off from idle or take over another controller.
                if (status.get('driver') == 'web:' + route.owner
                        and route.state.get('motion') in ('driving', 'turning')
                        and not route.state.get('batteryHome')):
                    self.trip = route.state['routeId']
                    self.started = now
                    print('Battery reserve · braking for Home', self.trip, flush=True)
                    return
                reason = 'Battery reserve · no active waypoint motion'
            elif (self.trip == route.state.get('routeId') and now - self.started < 180. and
                  (route.state.get('batteryHome') or now - self.started < 5.)):
                return
            else:
                reason = 'Battery return expired. Recharge before driving.'
        elif target is not None:
            reason = 'Battery return unavailable. Check Home and localization.'
        self._stop(d, status, reason, now)

    def permit(self, d, drive, route_token, home_command):
        """Only the same private runner can move after reserve. Zero is always allowed."""
        state = (drive.get('battery') or {}).get('state')
        if state in ('critical', 'stale', 'unknown'):
            return False
        if state != 'reserve':
            return self.trip is None and not home_command
        return (home_command and route_token is not None and self.trip is not None
                and self.trip == d.routes.state.get('routeId') and time.monotonic() - self.started < 180.
                and self._eligible(d, drive, d.routes.battery_target))
