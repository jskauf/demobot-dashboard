"""Isolate camera delivery and both USB receivers from the motion supervisor.

The local GET socket has no motor, route, map or Follow operations. Only
the inherited socketpair carries private Follow observations. An independent
reader exchanges at most one request at a time and publishes by replacement.
"""
import json
import os
from pathlib import Path
import socket
import subprocess
import sys
import threading
import time

from control_bus import PERCEPTION_ADDRESS, Service, read_packet, send_packet
from uwb import now_ms

MAX_REPLY = 1024 * 1024
# The input cache must never extend an individual sensor's original deadline.
MAX_AGE = .15


def read_only(dispatch):
    def guarded(meta, body):
        path = meta.get('path', '').partition('?')[0]
        camera = path == '/api/camera.jpg'
        if (meta.get('method') != 'GET' or body or not (
                (meta.get('op') == 'ros' and camera) or
                (meta.get('op') == 'web' and
                 (camera or path in ('/api/camera-preview.jpg', '/api/uwb'))))):
            return {'status': 403, 'kind': 'application/json', 'headers': {}}, b'{}'
        return dispatch(meta, body)
    return guarded


class Inputs:
    def __init__(self):
        self.lock = threading.Lock()
        self.changed = threading.Event()
        self.generation = 0
        self.enabled = False
        self.latest = None
        self.frame = (0, 0.)

    def enable(self, enabled):
        # Called under drive_lock. Never wait for a child, USB or a socket.
        with self.lock:
            self.generation += 1
            self.enabled = enabled
            self.latest = None
            self.changed.set()

    def camera_id(self):
        frame, at = self.frame
        return frame if time.monotonic() - at < .4 else 0

    def observation(self):
        with self.lock:
            item = self.latest
        if item is None or time.monotonic() - item[0] >= MAX_AGE:
            return None
        return item[1]

    def read(self):
        result = self.observation()
        return (result['camera'], result['reason']) if result else (None, 'unavailable')

    def radio(self):
        return self.follow_pair(self.observation())[0]

    @staticmethod
    def follow_pair(result):
        if result:
            # Measure age at consumption, retaining every original row time.
            return dict(result['radio'], now=now_ms()), (result['camera'],result['reason'])
        return dict(epoch='', now=now_ms(), link_generation=0, link_since={}, online=[], rows=[]), (None,'unavailable')

    def exchange(self, sock, drive):
        with self.lock:
            self.changed.clear()
            enabled, generation = self.enabled, self.generation
        issued = time.monotonic()
        # Exposure startup needs only this parked-state subset. No credentials.
        state = None
        if drive:
            state = {key: drive.get(key) for key in
                     ('online', 'armed', 'fault', 'follow_active', 'rpm', 'rpm_stamp_ms')}
            state['driver'] = bool(drive.get('driver'))
        sock.settimeout(.35)
        send_packet(sock, dict(enabled=enabled, generation=generation, drive=state))
        reply, data = read_packet(sock, issued+.35, MAX_REPLY)
        if reply.get('generation') != generation:
            raise ValueError('Mismatched perception response')
        self.frame = (reply['frame'], issued)
        if enabled:
            result = json.loads(data)
            if not isinstance(result, dict) or not all(k in result for k in ('camera','radio','reason')):
                raise ValueError('Incomplete Follow observations')
            with self.lock:
                if generation == self.generation:
                    self.latest = (issued, result)
        return issued + (1/80 if enabled else .05)

    def connect(self, stop, sample):
        parent, child = socket.socketpair()
        with parent:
            with child:
                worker = subprocess.Popen(
                    [sys.executable, '-Bu', str(Path(__file__).resolve()), str(child.fileno())],
                    stdin=subprocess.DEVNULL, pass_fds=(child.fileno(),))
            try:
                # Give imports and hardware setup their own startup budget.
                parent.settimeout(8)
                if parent.recv(1) != b'R':
                    raise ConnectionError('Perception worker failed to start')
                while not stop.is_set():
                    due = self.exchange(parent, sample('drive_status', .35)[1])
                    self.changed.wait(max(0., due - time.monotonic()))
            finally:
                with self.lock:
                    self.latest = None
                    self.frame = (0, 0.)
                parent.close()
                try:
                    worker.wait(timeout=3)
                except subprocess.TimeoutExpired:
                    worker.kill()
                    worker.wait()

    def run(self, stop, sample):
        while not stop.is_set():
            try:
                self.connect(stop, sample)
            except (OSError, EOFError, TypeError, KeyError, ValueError) as exc:
                print('Perception worker disconnected', type(exc).__name__, flush=True)
            stop.wait(1.)


def serve_inputs(sock, app):
    generation = None
    sock.sendall(b'R')
    while not app.stop_event.is_set():
        request, _ = read_packet(sock, time.monotonic()+2., 0)
        # The worker has its own sample store. Only camera warm-up reads
        # this parked-state sample and checks the original wheel timestamp.
        app.record('drive_status', request['drive'])
        if generation != request['generation']:
            generation = request['generation']
            app.bearings.enable(request['enabled'])
        body = b''
        if request['enabled']:
            camera, reason = app.bearings.read()
            body = json.dumps(dict(camera=camera, reason=reason, radio=app.uwb.latest_for_follow()),
                              allow_nan=False, separators=(',', ':')).encode()
        send_packet(sock, dict(generation=generation, frame=app.sample('camera')[0]), body)


def worker_main(fd):
    from compute_pool import limit_background
    limit_background()
    from concurrent.futures import ThreadPoolExecutor
    from types import SimpleNamespace
    import signal
    import dashboard as app
    import onboard
    from uwb import ANCHORS
    for sig in (signal.SIGTERM, signal.SIGINT):
        signal.signal(sig, lambda *_: app.stop_event.set())
    # Frame IDs use the existing 32-bit camera stream prefix.
    app.sequence = int(time.monotonic()*1000) % (1 << 31)
    handler = read_only(onboard.dispatcher(app, SimpleNamespace(port=0, origin=[])))
    with socket.socket(fileno=fd) as sock, Service(handler, PERCEPTION_ADDRESS) as service, \
            ThreadPoolExecutor(max_workers=4+len(ANCHORS)) as pool:
        pool.submit(service.serve_forever, .1)
        pool.submit(app.repeat, app.camera)
        pool.submit(app.bearings.run, app.stop_event)
        pool.submit(app.watch_hardware)
        for anchor in ANCHORS:
            pool.submit(app.uwb.run, anchor, app.stop_event)
        try:
            serve_inputs(sock, app)
        except (EOFError, ConnectionError):
            pass
        finally:
            app.stop_event.set()
            with app.lock:
                running = list(app.commands)
            for proc in running:
                if proc.poll() is None:
                    proc.terminate()
            app.people.close()
            service.shutdown()


if __name__ == '__main__':
    worker_main(int(sys.argv[1]))
