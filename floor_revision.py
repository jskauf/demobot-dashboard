"""Persistent LiDAR evidence worker. Only the supervisor publishes map changes."""
from base64 import b64decode, b64encode
import json
import math
import os
import queue
import select
import socket
import subprocess
import sys
import time
import zlib

if __name__ == '__main__':
    from compute_pool import limit_background
    limit_background()
    try:
        os.nice(3)
    except (AttributeError, OSError):
        pass

import numpy as np

from control_bus import MAX_DATA, read_packet, send_packet
from floor_updates import Edits, Evidence
from map_display import GridTile

FRAME_AGE = .25
TIMEOUT = .5


def _pack(edits):
    return dict(hits=len(edits.hit), clears=len(edits.clear)), edits.hit.tobytes() + edits.clear.tobytes()


def _unpack(meta, data):
    h, c = meta['hits'], meta['clears']
    if (type(h) is not int or type(c) is not int or min(h, c) < 0 or
            (h+c)*16 > len(data)):
        raise ValueError('Invalid edit counts')
    points = np.frombuffer(data, dtype=np.float64, count=(h+c)*2).reshape(-1, 2)
    return Edits(points[:h], points[h:]), memoryview(data)[(h+c)*16:]


def _inflate(grid, data):
    n = grid['width'] * grid['height']
    stream = zlib.decompressobj()
    raw = stream.decompress(data, n+1)
    if len(raw) != n or not stream.eof:
        raise ValueError('Invalid floor revision size')
    return raw


def _serve(sock):
    """Single writer for temporal votes. No dashboard, GPIO or drive imports."""
    evidence = base = geometry = None
    due = 0
    sock.sendall(b'R')
    while True:
        # The parent can stay parked without a verified map indefinitely.
        select.select([sock], [], [])
        meta, data = read_packet(sock, time.monotonic()+2., MAX_DATA)
        if meta['op'] == 'seed':
            edits, _ = _unpack(meta, data)
            evidence = Evidence(edits)
            geometry = meta['geometry']
            continue
        if meta['op'] == 'base':
            base = meta['grid']
            base['raw_cells'] = _inflate(base, data)
            continue
        if meta['op'] != 'scan' or evidence is None or base is None:
            raise ValueError('Floor worker out of sequence')
        scan = dict(stamp=meta['stamp'], points=json.loads(data))
        evidence.observe(base, scan, meta['pose'], geometry)
        reply = dict(seq=meta['seq'])
        body = b''
        if meta.get('local'):
            # The displayed raster, never the saved floor, is the base for
            # these crossings. Only report native cells, never a drive grid.
            x,y,_ = meta['pose']
            r = evidence.policy.endpoint_m
            visible = [i for i, points in evidence.removed.items()
                       if any(math.hypot(px-x,py-y) <= r for px,py in points)]
            body = np.asarray(visible[:4096], dtype='<u4').tobytes()
        elif evidence.dirty and time.monotonic() >= due:
            edits = evidence.freeze()
            counts, body = _pack(edits)
            reply.update(counts)
            raw = edits.apply(base)
            if raw != base['raw_cells']:
                body += zlib.compress(raw, 1)
            evidence.dirty = False
            due = time.monotonic()+.5
        send_packet(sock, reply, body)


class Worker:
    """One request at a time on a private socket inherited only by the child."""
    def __init__(self):
        self.process = self.sock = None
        self.seq = 0
        self.reset()

    def reset(self):
        self.epoch = self.base = self.seed = None

    def start(self, stop):
        self.sock, peer = socket.socketpair()
        with peer:
            self.process = subprocess.Popen(
                [sys.executable, '-B', os.path.abspath(__file__), str(peer.fileno())],
                pass_fds=(peer.fileno(),), stdin=subprocess.DEVNULL,
                env=dict(os.environ, OPENBLAS_NUM_THREADS='1', OMP_NUM_THREADS='1'))
        deadline = time.monotonic()+10
        while not stop.is_set():
            if select.select([self.sock], [], [], .1)[0]:
                if self.sock.recv(1) != b'R':
                    raise ConnectionError('Floor worker exited at startup')
                return
            if time.monotonic() >= deadline:
                raise TimeoutError('Floor worker startup delayed')

    def close(self):
        if self.sock is not None:
            self.sock.close()
        if self.process is not None:
            try:
                self.process.wait(.15)
            except subprocess.TimeoutExpired:
                self.process.kill()
                self.process.wait()
        self.reset()

    def observe(self, epoch, base, seed, scan, pose, geometry, *, local=False):
        self.sock.settimeout(TIMEOUT)
        if self.epoch != epoch or self.seed is not seed:
            counts, body = _pack(seed)
            send_packet(self.sock, dict(op='seed', geometry=geometry, **counts), body)
            self.epoch, self.seed = epoch, seed
        # SLAM already compressed this immutable tile. Send it once per source
        # revision, not with each revolution or each new set of learned edits.
        if self.base is not base:
            send_packet(self.sock, dict(op='base', grid=base['tile'].geometry()), b64decode(base['cells']))
            self.base = base
        self.seq += 1
        meta = dict(op='scan', stamp=scan['stamp'], pose=pose, seq=self.seq, local=local)
        send_packet(self.sock, meta, json.dumps(scan['points'], allow_nan=False, separators=(',', ':')).encode())
        reply, data = read_packet(self.sock, time.monotonic()+TIMEOUT, MAX_DATA)
        if reply.get('seq') != self.seq:
            raise ValueError('Mismatched floor response')
        if local:
            return np.frombuffer(data,dtype='<u4').tolist()
        if 'hits' not in reply:
            return None
        edits, compressed = _unpack(reply, data)
        self.seed = edits
        if not compressed:
            return edits, (base['tile'], base)
        raw = _inflate(base, compressed)
        tile = GridTile(base, raw)
        return edits, (tile, dict(base, tile=tile, raw_cells=raw, cells=b64encode(compressed).decode()))


def _epoch(d, ticket):
    return ticket, d.map_library.instance, d.map_library.active_id


def enqueue_frame(d, ticket, sweep, pose):
    """One producer, one waiting frame. Never block the live obstacle reader."""
    frame = (_epoch(d, ticket), sweep, pose)
    try:
        d.floor_frames.put_nowait(frame)
    except queue.Full:
        try:
            d.floor_frames.get_nowait()
        except queue.Empty:
            pass
        d.floor_frames.put_nowait(frame)


def _local_view(d, worker, epoch, scan, pose):
    """Keep nearby crossings visible without learning in a disputed frame."""
    def current():
        status = getattr(d.map_library,'position_status',None) or {}
        return (status.get('drift') and status.get('state') == 'disagree'
                and not d.stop_event.is_set() and not d.map_reset['pending']
                and _epoch(d,d.map_reset['ticket']) == epoch
                and 0 <= time.time()-scan['stamp'] <= FRAME_AGE)

    if not current():
        worker.reset()
        return
    with d.lock:
        rev, grid = d.sample('follow_grid',math.inf)
    if not grid:
        worker.reset()
        return
    # Never share votes across a tile change, pose discontinuity, scan
    # outage, or return to the authoritative map. The live sensor layer
    # still overlays every current hit, including newly arrived obstacles.
    key = (*epoch, 'local', rev)
    if worker.epoch == key:
        stamp, prior = worker.anchor
        dt = scan['stamp']-stamp
        if (not 0 < dt <= FRAME_AGE or math.dist(prior[:2],pose[:2]) > .08+dt or
                abs(math.remainder(prior[2]-pose[2], math.tau)) > .15+3*dt):
            worker.reset()
    worker.anchor = scan['stamp'],pose
    cells = worker.observe(key,grid,d.empty_floor,scan,pose,d.robot_geometry,local=True)
    with d.lock:
        if current() and d.sample('follow_grid',math.inf)[1] is grid:
            d.record('local_crossings',dict(id=grid['id'],stamp=scan['stamp'],cells=cells))
        else:
            worker.reset()


def _process(d, worker, frame):
    epoch, scan, pose = frame

    def trusted():
        return (not d.stop_event.is_set() and d.floor_trusted()
                and 0 <= time.time()-scan['stamp'] <= FRAME_AGE)

    def matches():
        return not d.map_reset['pending'] and epoch == _epoch(d, d.map_reset['ticket'])

    if not trusted():
        _local_view(d,worker,epoch,scan,pose)
        return
    with d.lock:
        revision, base = d.sample('source_grid', math.inf)
        _, current = d.sample('follow_grid', math.inf)
        seed = d.floor_edits
        if base is None or current is None or not matches():
            worker.reset()
            return
    proposal = worker.observe(epoch, base, seed, scan, pose, d.robot_geometry)
    # Compare large immutable buffers outside the lock. Reject stale work
    # instead of publishing (or carrying uncommitted edits to the next frame).
    changed = proposal and proposal[1][1]['raw_cells'] != current['raw_cells']
    if not trusted():
        worker.reset()
        return
    with d.lock:
        latest_id, latest = d.sample('source_grid', math.inf)
        if (not matches() or seed is not d.floor_edits or latest is not base
                or revision != latest_id or current is not d.sample('follow_grid', math.inf)[1]):
            worker.reset()
            return
        if proposal:
            d.floor_edits, pair = proposal
            if changed:
                d.publish_grid(pair)


def revise_floor(d):
    """Wait on the worker only on this background thread. Retain committed edits on failure."""
    while not d.stop_event.is_set():
        worker = Worker()
        try:
            worker.start(d.stop_event)
            while not d.stop_event.is_set():
                try:
                    frame = d.floor_frames.get(timeout=.25)
                except queue.Empty:
                    continue
                _process(d, worker, frame)
        except Exception as error:
            print('Floor revision interrupted', str(error)[:160], flush=True)
        finally:
            worker.close()
        d.stop_event.wait(1.)


if __name__ == '__main__':
    with socket.socket(fileno=int(sys.argv[1])) as channel:
        try:
            _serve(channel)
        except (EOFError, ConnectionError):
            pass
