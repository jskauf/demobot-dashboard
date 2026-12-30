"""Isolate saved-floor matching, calibration and extension learning from motor I/O.

Only this monitor owns the channel. There is one request in flight and no
frame queue. The child has no controller, map mutation or drive interface.
"""
import json
import logging
import os
from pathlib import Path
import select
import socket
import subprocess
import sys
import threading
import time

from control_bus import MAX_DATA, read_packet, send_packet

log = logging.getLogger(__name__)


def serve(sock):
    from compute_pool import limit_background
    limit_background()
    from live_position import LivePosition
    from local_wall_vote import vote
    from drift_review import project, fresh_frame
    from map_matching import prepare_map
    from correction_clock import WallVotes
    stopped = threading.Event()
    responses = []
    key = None
    monitor = LivePosition(lambda: key, lambda: packet, lambda _: reference,
                           lambda _, value: responses.append(value),
                           extension_loader=lambda _: saved)
    monitor.start(stopped, external_sampler=True)
    send_packet(sock, dict(ready=True))
    try:
        while True:
            select.select([sock], [], [])
            msg, data = read_packet(sock, time.monotonic()+5, MAX_DATA)
            if msg['op']=='seed':
                key = tuple(msg['key'])
                reference, saved, preview = json.loads(data)
                votes = WallVotes()
                supplemental = None
                # Prepare maps before requesting a fresh scan. No stale
                # startup frame can contribute evidence or calibration.
                monitor._reset(key)
                packet = (False, {}, {}, {})
                monitor._sample()
                if preview and preview != reference and preview != saved:
                    try:
                        supplemental = prepare_map(preview)
                    except (ValueError, OSError):
                        log.warning('Optional saved SLAM raster unavailable')
                monitor.review.drift = msg['drift']
                sent = set()
                send_packet(sock, dict(seeded=monitor.grid is not None))
                continue
            if msg['op']!='scan' or not key or tuple(msg['key'])!=key:
                raise ValueError('Wrong position session')
            packet = json.loads(data)
            responses.clear()
            monitor._sample()
            extension = monitor.extension
            added = ()
            if extension and len(extension.confirmed)>len(sent):
                added = list(extension.confirmed - sent)
                sent.update(added)
            result = responses[-1] if responses else None
            tile, pose, scan, geometry = packet
            review = pose.get('frame_review')
            if review and result and not result.get('drift') and tile:
                frame = fresh_frame(pose, scan, geometry, time.time())
                if (frame and round(frame.stamp*1000)==pose.get('pose_stamp_ms')==pose.get('odom_stamp_ms')
                        and frame.stamp*1000 > review['stamp']):
                    prior = project(*review['before'], frame.odom)
                    check = vote(monitor.grid, extension.saved if extension else None,
                                 supplemental, frame, prior)
                    result['frameVote'] = check
                    result['frameProof'] = votes.add(review['id'], frame, check)
                else:
                    votes.clear()
            else:
                votes.clear()
            payload = json.dumps([result, added], allow_nan=False,
                                 default=lambda value: value.item()).encode()
            send_packet(sock, dict(seq=msg['seq'], extension=extension is not None), payload)
    finally:
        stopped.set()


class PositionMonitor:
    def __init__(self, context, snapshot, reference_loader, report, *, scan_event, extension_loader,
                 preview_loader=None):
        self.preview_loader = preview_loader
        self.context, self.snapshot, self.report = context, snapshot, report
        self.reference, self.extension, self.event = reference_loader, extension_loader, scan_event
        self.lock = threading.Lock()
        self.key = self.sock = self.child = self.saved = None
        self.cells = set()
        self.drift = self.can_save = False
        self.seq = 0

    def freeze_extension(self, identity, instance):
        # Called under the map operation lock. No IPC or image work here.
        with self.lock:
            if self.can_save and self.key and self.key[:2]==(instance, identity):
                return self.saved, frozenset(self.cells)

    def start(self, stop_event):
        self.stop = stop_event
        self.thread = threading.Thread(target=self._run, name='wall-check', daemon=True)
        self.thread.start()

    def _open(self):
        self.sock, peer = socket.socketpair()
        self.sock.settimeout(8)
        with peer:
            self.child = subprocess.Popen([sys.executable,'-B','-u',str(Path(__file__).resolve()),
                                           str(peer.fileno())], pass_fds=(peer.fileno(),),
                                          env=dict(os.environ, OPENBLAS_NUM_THREADS='1', OMP_NUM_THREADS='1'))
        if not read_packet(self.sock, time.monotonic()+8, 0)[0].get('ready'):
            raise ValueError('Position worker did not start')

    def _close(self):
        if self.sock:
            self.sock.close()
            self.sock = None
        if self.child:
            try:
                self.child.wait(.25)
            except subprocess.TimeoutExpired:
                self.child.kill()
                self.child.wait()
            self.child = None
        self.seeded = None

    def _seed(self, key):
        saved = self.extension(key[1])
        preview = self.preview_loader(key[1]) if saved and self.preview_loader else None
        body = json.dumps([self.reference(key[1]),saved,preview],allow_nan=False).encode()
        if len(body)>MAX_DATA:
            raise ValueError('Floor previews exceed position channel limit')
        self.sock.settimeout(5)
        send_packet(self.sock,dict(op='seed',key=key,drift=self.drift),body)
        if not read_packet(self.sock,time.monotonic()+6,0)[0].get('seeded'):
            raise ValueError('Floor unavailable')
        self.saved = saved
        self.seeded = key

    def _unavailable(self, key):
        with self.lock:
            self.can_save = False
        if key and self.context()==key:
            self.report(key,dict(state='unavailable',confirmed=False,drift=self.drift,
                                 rays=0,known=0,hits=0,sectors=0,support=None,stamp=None))

    def _sample(self):
        key = self.context()
        if key != self.key:
            with self.lock:
                self.key, self.saved, self.seeded = key, None, None
                self.can_save = self.drift = False
                self.cells.clear()
        if not key:
            return
        if self.sock is None:
            self._open()
        if self.seeded!=key:
            self._seed(key)
            if self.stop.is_set() or key!=self.context():
                return
        tile, pose, scan, geometry = self.snapshot()
        self.seq += 1
        self.sock.settimeout(.5)
        data = json.dumps([bool(tile),pose,scan,geometry],allow_nan=False).encode()
        send_packet(self.sock,dict(op='scan',key=key,seq=self.seq),data)
        header, data = read_packet(self.sock, time.monotonic()+.5, MAX_DATA)
        if header['seq']!=self.seq:
            raise ValueError('Mismatched position reply')
        decision, added = json.loads(data)
        if self.stop.is_set() or self.context()!=key:
            self.seeded = None
            return
        if decision is None:
            return
        stamp = decision.get('stamp')
        if stamp is not None and (stamp!=scan.get('stamp') or decision['scan_id']!=scan['id']
                                  or not -.02<=time.time()-stamp<=.35):
            self._unavailable(key)
            self.seeded = None
            return
        with self.lock:
            self.drift = decision['drift']
            self.cells.update(map(tuple, added))
            self.can_save = bool(self.saved and header['extension'] and stamp and not self.drift)
        self.report(key,decision)

    def _run(self):
        try:
            while not self.stop.is_set():
                self.event.wait(.20)
                self.event.clear()
                if self.stop.is_set():
                    break
                try:
                    self._sample()
                except Exception:
                    log.exception('Restarting position worker')
                    self._close()
                    self._unavailable(self.key)
                    self.stop.wait(1.)
        finally:
            self._close()


if __name__=='__main__':
    with socket.socket(fileno=int(sys.argv[1])) as link:
        try:
            serve(link)
        except (EOFError, BrokenPipeError, ConnectionResetError):
            pass
