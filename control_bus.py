"""Bounded local requests for the Pi supervisor, independent of the web process.

One socket per caller thread. An incomplete exchange poisons the connection.
Never transparently retry an operation, especially a motor command.
"""
import json
import os
from pathlib import Path
import resource
import socket
import socketserver
import stat
import struct
import threading
import time
from compute_pool import prefer_control_core, shorten_control_slice
from io import BytesIO
from urllib.request import Request

ADDRESS = Path(__file__).resolve().parent / '.onboard' / 'control.sock'
PERCEPTION_ADDRESS = ADDRESS.with_name('perception.sock')
HEADER = struct.Struct('!II')
MAX_META = 128 * 1024
MAX_DATA = 16 * 1024 * 1024

def receive(sock, n, deadline):
    buf = bytearray(n)
    view = memoryview(buf)
    while view:
        left = deadline - time.monotonic()
        if left <= 0:
            raise TimeoutError('IPC deadline exceeded')
        sock.settimeout(left)
        size = sock.recv_into(view)
        if size == 0:
            raise EOFError
        view = view[size:]
    return buf

def read_packet(sock, deadline, ceiling):
    size, n = HEADER.unpack(receive(sock, HEADER.size, deadline))
    if not 1 <= size <= MAX_META or n > ceiling:
        raise ValueError('Invalid local message size')
    header = json.loads(receive(sock, size, deadline))
    if not isinstance(header, dict):
        raise ValueError('Invalid local header')
    return header, receive(sock, n, deadline)

def send_packet(sock, header, body=b''):
    meta = json.dumps(header, separators=(',', ':'), allow_nan=False).encode()
    if len(meta) > MAX_META or len(body) > MAX_DATA:
        raise ValueError('Local payload too large')
    prefix = HEADER.pack(len(meta), len(body)) + meta
    if len(body) <= 32768:
        sock.sendall(prefix + body)
    else:
        sock.sendall(prefix)
        sock.sendall(body)

class Peer(threading.local):
    def __init__(self, address=ADDRESS):
        self.address = str(address)
        self.conn = None

    def close(self):
        if self.conn is not None:
            self.conn.close()
            self.conn = None

    def call(self, meta, body=b'', timeout=1.):
        end = time.monotonic() + timeout
        try:
            if self.conn is None:
                self.conn = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
                self.conn.settimeout(timeout)
                self.conn.connect(self.address)
            self.conn.settimeout(timeout)
            send_packet(self.conn, meta, body)
            return read_packet(self.conn, end, MAX_DATA)
        except (ValueError, OSError, EOFError, struct.error) as exc:
            self.close()
            raise OSError('Local controller exchange failed') from exc

class Service(socketserver.ThreadingMixIn, socketserver.UnixStreamServer):
    daemon_threads = True
    request_queue_size = 48

    def __init__(self, dispatch, address=ADDRESS):
        self.dispatch = dispatch
        path = Path(address)
        path.parent.mkdir(mode=0o700, exist_ok=True)
        st = path.parent.lstat()
        if not stat.S_ISDIR(st.st_mode) or st.st_uid != os.geteuid() or st.st_mode & 0o077:
            raise PermissionError('Private control directory required')
        if path.exists():
            if not stat.S_ISSOCK(path.lstat().st_mode):
                raise FileExistsError(path)
            with socket.socket(socket.AF_UNIX) as check:
                check.settimeout(.2)
                try:
                    check.connect(str(path))
                except ConnectionRefusedError:
                    path.unlink()
                else:
                    raise OSError('Another controller is running')
        super().__init__(str(path), Channel)
        self.path = path
        os.chmod(path, 0o600)

    def server_close(self):
        super().server_close()
        if getattr(self,'path',None):
            self.path.unlink(missing_ok=True)
            self.path = None

class FramedReader:
    """One recv for the usual small request. Keep fragmented and pipelined frames distinct."""
    def __init__(self):
        self.pending = b''
        self.first_us = 0
        self.wait_us = None

    def read(self, sock, deadline, ceiling):
        packet = self.pending
        self.pending = b''
        self.wait_us = None
        if not packet:
            left = deadline - time.monotonic()
            if left <= 0:
                raise TimeoutError('IPC deadline exceeded')
            sock.settimeout(left)
            self.wait_us = time.monotonic_ns() // 1000
            packet = sock.recv(16384)
            if not packet:
                raise EOFError
        self.first_us = time.monotonic_ns() // 1000
        if len(packet) < HEADER.size:
            packet += receive(sock, HEADER.size-len(packet), deadline)
        size, n = HEADER.unpack_from(packet)
        if not 1 <= size <= MAX_META or n > ceiling:
            raise ValueError('Invalid local message size')
        split = HEADER.size + size
        end = split + n
        if len(packet) < end:
            packet += receive(sock, end-len(packet), deadline)
        header = json.loads(packet[HEADER.size:split])
        if not isinstance(header, dict):
            raise ValueError('Invalid local header')
        self.pending = packet[end:]
        return header, packet[split:end]


class ControlProfile(threading.local):
    stat_fd = None
    after_ack = None
    builder = None
    expires_us = None
    active = False
    lock_ns = 0


profile = ControlProfile()
_active_channel = None


def _switches():
    if hasattr(resource, 'RUSAGE_THREAD'):
        try:
            r = resource.getrusage(resource.RUSAGE_THREAD)
            return r.ru_nvcsw, r.ru_nivcsw
        except (OSError, ValueError):
            pass
    return None


def _runnable_us():
    if profile.stat_fd is not None:
        try:
            return int(os.pread(profile.stat_fd, 128, 0).split()[1]) // 1000
        except (OSError, ValueError, IndexError):
            pass
    return None


def mark_ack():
    if profile.active:
        profile.after_ack = time.thread_time_ns(), _switches()


def _post_ack():
    cpu, switches = profile.after_ack
    result = dict(post_ack_cpu_us=(time.thread_time_ns()-cpu)//1000)
    end = _switches()
    if switches and end:
        result.update(voluntary=end[0]-switches[0], involuntary=end[1]-switches[1])
    return result


def channel_delay():
    # Called by the one-second CPU sampler, never by a command. A process
    # restart or new reader resets the cumulative kernel delay counter.
    active = _active_channel
    if active is not None:
        tid, stamp = active
        if time.monotonic() - stamp < 2:
            try:
                delay = int(Path(f'/proc/self/task/{tid}/schedstat').read_text().split()[1])
                return dict(channelTid=tid, channelRunqueueUs=delay//1000)
            except (OSError,ValueError,IndexError):
                pass
    return {}


class Channel(socketserver.BaseRequestHandler):
    def handle(self):
        sock = self.request
        global _active_channel
        tid = threading.get_native_id()
        reader = FramedReader()
        previous_write = None
        previous_queue = None
        control_reader = False
        try:
            while True:
                meta, body = reader.read(sock, time.monotonic()+120, 2_000_000)
                trace = meta.get('profile') is True and meta.get('op') in ('snapshot', 'command')
                # One thread per connection. The planner, ROS, operator
                # and Stop channels retain the entire allowed CPU set.
                if trace and not control_reader:
                    prefer_control_core()
                    shorten_control_slice()
                    control_reader = True
                    try:
                        profile.stat_fd = os.open('/proc/thread-self/schedstat', os.O_RDONLY | os.O_CLOEXEC)
                    except OSError:
                        profile.stat_fd = None
                if trace:
                    received = time.monotonic_ns()
                    start_cpu = time.thread_time_ns()
                    _active_channel = (tid, received/1e9)
                    profile.lock_ns = 0
                    profile.after_ack = None
                profile.active = trace
                response, data = self.server.dispatch(meta, body)
                if trace:
                    dispatched = time.monotonic_ns() // 1000
                sock.settimeout(1.5)
                if trace:
                    # Local timestamps only. No user- or client-supplied
                    # timing data participates in authorization or expiry.
                    ready = time.monotonic_ns() // 1000
                    profile.active = False
                    response = dict(response, wait_us=reader.wait_us, first_us=reader.first_us,
                                    received_us=received//1000,
                                    sample_lock_us=profile.lock_ns//1000,
                                    handler_cpu_us=(time.thread_time_ns()-start_cpu)//1000,
                                    dispatched_us=dispatched, ready_us=ready)
                    if profile.after_ack is not None:
                        response.update(_post_ack())
                        if previous_queue is not None:
                            response.update(previous_queue)
                    if previous_write:
                        response['previous_write_us'] = previous_write
                send_packet(sock, response, data)
                previous_write = time.monotonic_ns()//1000 if trace else None
                if trace and meta['op'] == 'command':
                    # Reading procfs can release the GIL. Do it after the reply,
                    # never inside the drive lock or the command round trip.
                    # This is cumulative over the thread, including intervening
                    # sensor reads. Compare successive stamps for the same TID.
                    wait = _runnable_us()
                    previous_queue = (dict(prev_queue_us=wait, prev_queue_tid=tid,
                                           prev_queue_stamp_us=time.monotonic_ns()//1000)
                                      if wait is not None else None)
        except (OSError, EOFError, ValueError, TypeError, KeyError, struct.error):
            return
        finally:
            if profile.stat_fd is not None:
                os.close(profile.stat_fd)
                profile.stat_fd = None

bridge = Peer()
camera_bridge = Peer(PERCEPTION_ADDRESS)

def open_bridge(request, timeout=1.):
    """ROS uses a persistent local connection, with the original bearer checks."""
    req = request if isinstance(request, Request) else Request(request)
    data = req.data or b''
    path = req.selector
    link = camera_bridge if path.partition('?')[0] == '/api/camera.jpg' else bridge
    meta, body = link.call(dict(op='ros', method=req.get_method(), path=path,
                                  headers=req.header_items()), data, timeout)
    if meta['status'] not in (200, 204):
        raise OSError('Sensor request rejected')
    response = BytesIO(body)
    response.status, response.headers = meta['status'], meta['headers']
    return response
