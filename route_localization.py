"""Supervisor-side waypoint brake. Only the normal route runner can resume.

All writes happen under drive_lock. Sensor readers see immutable snapshots
without taking that lock. No command, owner ID or lease enters a snapshot.
"""
import time


class RouteLocalization:
    def __init__(self):
        self.owner = None
        self.epoch = 0
        self.publication = None
        self.pending = False
        self.conflict = False

    def snapshot(self, token):
        current = self.publication
        return current[1] if current and current[0] == token else None

    def _publish(self, d, blocked, checked):
        data = dict(epoch=self.epoch, blocked=blocked, checked=checked)
        if data != self.snapshot(d.routes.token):
            with d.lock:
                d.invalidate_decision('map_pose')
                self.publication = d.routes.token, data

    def _end(self, d, reason):
        d.routes.stop(reason, block_zero=True)
        d.botdrive('/stop', {})
        return False

    def poll(self, d, *, moving=False, echo=None):
        """Check both at command dispatch and independently from watch_drive.

        A False means the caller must suppress motion. A new episode always
        brakes here, including if the runner is stalled on an old snapshot.
        """
        r, lib = d.routes, d.map_library
        if not r.proc or r.cancelled or not r.state.get('running') or not r.token:
            return False
        status = lib.position_status or {}
        blocked = bool(status.get('wallConflict') or status.get('drift'))
        if not blocked and not self.pending:
            return True
        owner = (r.token, r.arm_session, lib.instance, lib.active_id, d.map_reset['ticket'])
        if self.owner != owner:
            if self.pending and self.owner[0] == r.token:
                return self._end(d, 'Route stopped · localization session changed')
            self.owner, self.conflict, self.pending = owner, False, False
        if blocked and not self.conflict:
            if not self.pending:
                self.deadline = time.monotonic()+8.
            self.pending = True
            self.epoch += 1
            self._publish(d, True, 0)
            if r.state.get('voiceMove') or r.state.get('batteryHome'):
                return self._end(d, 'Route stopped · live walls disagree with the map')
            code, ack = d.botdrive('/cmd', dict(id=r.owner, pin=r.pin, v=0, w=0,
                                               arm_session=r.arm_session))
            d.last_web_motion = (0., 0., 0.)
            if code!=200 or not ack.get('mine') or not ack.get('armed') or ack.get('estop') or ack.get('fault'):
                return self._end(d, 'Route stopped · could not confirm localization brake')
            self.braked = time.time()
            print('Waypoint paused for live wall verification', self.epoch, flush=True)
        self.conflict = blocked
        if not self.pending:
            return True
        if time.monotonic() >= self.deadline:
            return self._end(d, 'Route stopped · live wall check timed out')
        checked = status.get('stamp') or 0
        now = time.time()
        ready = (not blocked and not lib.blocked and not d.map_reset['pending']
                 and status.get('state')=='agree' and status.get('stationarySupport')
                 and self.braked < checked and -.03 <= now-checked <= .35)
        self._publish(d, not ready, round(checked*1000) if ready else 0)
        if not (ready and moving and type(echo) is int and echo == self.epoch):
            return False
        # A stale command decided before the brake cannot acknowledge this
        # epoch. The controller echoes it only after a fresh stationary plan.
        drive = d.sample('drive_status', .35)[1] or {}
        stamp = drive.get('rpm_stamp_ms') or 0
        if (drive.get('rpm') != [0,0] or not drive.get('armed') or not drive.get('online')
                or drive.get('estop') or drive.get('fault') or drive.get('web_arm_session') != r.arm_session
                or stamp <= self.braked*1000 or not -.03 <= now-stamp/1000 <= .3):
            return False
        self.pending = False
        print('Waypoint wall check passed', self.epoch, flush=True)
        return True
