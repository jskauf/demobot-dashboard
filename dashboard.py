"""DemoBot sensor collection and same-origin web interface."""

import argparse
from base64 import b64decode, b64encode
import binascii
from concurrent.futures import ThreadPoolExecutor
import gzip
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from io import BytesIO
from ipaddress import ip_address, ip_network
import json
import math
from pathlib import Path
import re
import signal
import subprocess
import threading
import time
from urllib.error import HTTPError
from urllib.request import Request, urlopen
import zlib

from PIL import Image
from smbus2 import SMBus, i2c_msg

ROOT = Path(__file__).resolve().parent
CAMERA = '/dev/v4l/by-id/usb-Arducam_Technology_Co.__Ltd._Arducam_1080P_Low_Light_UC684-video-index0'
LIDAR_PORT = '/dev/serial/by-id/usb-Silicon_Labs_CP2102N_USB_to_UART_Bridge_Controller_c0778d14b9d5ef11b3e4694b49d2c684-if00-port0'
LIDAR_SDK = Path.home() / 'rplidar_sdk/output/Linux/Release/ultra_simple'
TEMP_TYPE = Path('/sys/class/thermal/thermal_zone0/type')
channels = range(5)
lock = threading.Lock()
drive_lock = threading.Lock()
stop_event = threading.Event()
ros_token = ''
ros_channels = []
robot_geometry = {}
samples = {}
commands = {}
sequence = 0

def record(key, value):
    global sequence
    with lock:
        sequence += 1
        samples[key] = (sequence, time.monotonic(), value)
        return sequence

def sample(key, maximum_age=3):
    with lock:
        sample_id, stamp, value = samples.get(key, (0, 0, None))
    if value is not None and time.monotonic() - stamp <= maximum_age:
        return sample_id, value
    return 0, None

def hardware_process(key, args):
    proc = subprocess.Popen(args, stdout=subprocess.PIPE)
    with lock:
        commands[proc] = (key, time.monotonic())
    return proc

def close_process(proc):
    try:
        if proc.poll() is None:
            proc.send_signal(signal.SIGINT)
            try:
                proc.wait(timeout=2)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait()
    finally:
        proc.stdout.close()
        with lock:
            commands.pop(proc, None)

def camera():
    proc = hardware_process('camera', [
        'ffmpeg', '-nostdin', '-loglevel', 'error', '-f', 'v4l2', '-input_format', 'mjpeg',
        '-video_size', '1280x720', '-framerate', '5', '-i', CAMERA, '-vf', 'scale=640:360', '-q:v', '10',
        '-threads', '2', '-flush_packets', '1',
        '-f', 'mpjpeg', 'pipe:1',
    ])
    try:
        while not stop_event.is_set():
            line = proc.stdout.readline()
            if not line:
                return
            if not line.lower().startswith(b'content-length:'):
                continue
            length = int(line.split(b':', 1)[1])
            if not 0 < length < 2_000_000:
                return
            while (separator := proc.stdout.readline()) not in (b'\r\n', b'\n'):
                if not separator:
                    return
            frame = proc.stdout.read(length)
            if len(frame) == length and frame.startswith(b'\xff\xd8'):
                frame_id = record('camera', frame)
                with Image.open(BytesIO(frame)) as source:
                    preview = source.resize((320, 180), Image.Resampling.BILINEAR)
                    output = BytesIO()
                    preview.save(output, format='JPEG', quality=52)
                record('camera_preview', (frame_id, output.getvalue()))
    finally:
        close_process(proc)

def lidar():
    proc = hardware_process('lidar', ['stdbuf', '-oL', str(LIDAR_SDK), '--channel', '--serial', LIDAR_PORT, '460800'])
    pattern = re.compile(rb'(S?)\s*theta:\s*([\d.]+)\s+Dist:\s*([\d.]+)\s+Q:\s*(\d+)')
    points, last_angle = [], None
    try:
        for line in proc.stdout:
            match = pattern.search(line)
            if not match:
                continue
            start, angle, distance, quality = match.groups()
            angle, distance, quality = float(angle), float(distance) / 1000, int(quality)
            if start or (last_angle is not None and angle < last_angle - 180):
                if points:
                    record('lidar', points)
                points = []
            last_angle = angle
            if .05 <= distance <= 12 and quality > 0:
                points.append([angle, distance, quality])
    finally:
        close_process(proc)

def sample_range(bus, channel):
    bus.write_byte(0x70, 1 << channel)
    bus.i2c_rdwr(i2c_msg.write(0x57, [1]))
    time.sleep(.12)
    message = i2c_msg.read(0x57, 3)
    bus.i2c_rdwr(message)
    distance = int.from_bytes(bytes(list(message)), 'big') / 1_000_000
    if distance == 0:
        return {'state': 'no_echo', 'meters': None}
    if not .02 <= distance <= 4.5:
        return {'state': 'out_of_range', 'meters': None}
    return {'state': 'live', 'meters': distance}

def sample_imu_temperature():
    address = 0x69
    with SMBus(1) as bus:
        if bus.read_byte_data(address, 0x75) != 0x11:
            return
        power_mode = bus.read_byte_data(address, 0x6b)
        measuring_mode = power_mode & ~0x48
        if measuring_mode != power_mode:
            bus.write_byte_data(address, 0x6b, measuring_mode)
        try:
            if measuring_mode != power_mode:
                time.sleep(.06)
            raw = bus.read_i2c_block_data(address, 0x41, 2)
            record('imu', 25 + int.from_bytes(bytes(raw), 'big', signed=True) / 326.8)
        finally:
            if measuring_mode != power_mode:
                bus.write_byte_data(address, 0x6b, power_mode)

def measure_environment():
    last_imu = 0
    with SMBus(3) as bus:
        try:
            while not stop_event.is_set():
                for channel in channels:
                    try:
                        reading = sample_range(bus, channel)
                    except OSError:
                        reading = {'state': 'unavailable', 'meters': None}
                    record(f'ultrasonic_{channel}', reading)
                try:
                    if TEMP_TYPE.read_text().strip() == 'cpu-thermal':
                        celsius = int(TEMP_TYPE.with_name('temp').read_text()) / 1000
                        record('cpu', celsius)
                except (OSError, ValueError):
                    pass
                if time.monotonic() - last_imu > 2:
                    last_imu = time.monotonic()
                    try:
                        sample_imu_temperature()
                    except OSError:
                        pass
                stop_event.wait(.25)
        finally:
            try:
                bus.write_byte(0x70, 0)
            except OSError:
                pass

def repeat(collector):
    while not stop_event.is_set():
        try:
            collector()
        except (OSError, ValueError) as error:
            print(f'{collector.__name__}: {error}', flush=True)
        stop_event.wait(2)

def watch_hardware():
    while not stop_event.wait(1):
        now = time.monotonic()
        with lock:
            stale = [
                proc for proc, (key, start) in commands.items()
                if now - start > 8 and now - samples.get(key, (0, 0, None))[1] > 5
            ]
        for proc in stale:
            if proc.poll() is None:
                print('Restarting stale sensor stream', flush=True)
                proc.send_signal(signal.SIGINT)
                try:
                    proc.wait(timeout=2)
                except subprocess.TimeoutExpired:
                    proc.kill()

def botdrive(path, data=None):
    request = Request(f'http://127.0.0.1{path}')
    if data is not None:
        request.add_header('Content-Type', 'application/json')
        request.data = json.dumps(data).encode()
    try:
        with urlopen(request, timeout=.3) as result:
            status = json.load(result)
            return result.status, {key: status[key] for key in (
                'armed', 'online', 'estop', 'fault', 'volts', 'level', 'levels',
                'message', 'driver', 'rpm', 'remote', 'pin', 'mine',
            ) if key in status}
    except HTTPError as error:
        return error.code, {'error': 'Incorrect drive PIN' if error.code == 403 else 'Drive request rejected'}
    except (OSError, ValueError):
        return 503, {'error': 'Drive service unreachable'}


def map_image(payload):
    width = payload['width']
    height = payload['height']
    resolution = payload['resolution']
    origin = payload['origin']
    if not (type(width) is int and type(height) is int and 0 < width <= 2048 and 0 < height <= 2048):
        raise ValueError('Invalid map size')
    if not (.01 <= resolution <= .20 and len(origin) == 3 and all(math.isfinite(v) for v in origin)):
        raise ValueError('Invalid map geometry')
    decoder = zlib.decompressobj()
    raw = decoder.decompress(b64decode(payload['cells'], validate=True), width * height + 1)
    if len(raw) != width * height or not decoder.eof:
        raise ValueError('Invalid map cells')
    image = Image.frombytes('P', (width, height), raw).transpose(Image.Transpose.FLIP_TOP_BOTTOM)
    colors = []
    for cell in range(256):
        if cell > 100:
            colors.extend((18, 28, 35))
        else:
            weight = cell / 100
            colors.extend(tuple(round(a + (b - a) * weight) for a, b in zip((177, 196, 194), (40, 63, 65))))
    image.putpalette(colors)
    output = BytesIO()
    image.save(output, format='PNG', optimize=True)
    return {
        'width': width, 'height': height, 'resolution': resolution, 'origin': origin,
        'png': b64encode(output.getvalue()).decode(),
    }

def telemetry():
    camera_id, _ = sample('camera')
    lidar_id, points = sample('lidar')
    cpu_id, cpu = sample('cpu')
    imu_id, imu = sample('imu', 6)
    _, ros = sample('ros', 8)
    map_id, _ = sample('map', math.inf)
    _, pose = sample('map_pose', 4)
    if ros and pose:
        topics = [*ros['topics'], '/demobot/odom']
        if map_id:
            topics.append('/map')
        ros = {**ros, 'topics': topics}
    ultrasonic = {}
    for channel in channels:
        sample_id, reading = sample(f'ultrasonic_{channel}')
        ultrasonic[str(channel)] = {
            'id': sample_id,
            **(reading or {'state': 'unavailable', 'meters': None}),
        }
    return {
        'camera': {'id': camera_id},
        'lidar': {'id': lidar_id, 'points': points or []},
        'ultrasonic': ultrasonic,
        'thermal': {'cpu_id': cpu_id, 'cpu_c': cpu, 'imu_id': imu_id, 'imu_c': imu},
        'ros': ros or {'online': False, 'topics': []},
        'mapping': {'id': map_id, **(pose or {'pose': None, 'wheels_online': False})},
    }

class Handler(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"

    def end_headers(self):
        self.send_header('Cache-Control', 'no-store')
        self.send_header('X-Content-Type-Options', 'nosniff')
        self.send_header('Content-Security-Policy', "default-src 'none'; script-src 'self'; style-src 'self'; img-src 'self' blob:; connect-src 'self'; frame-ancestors 'none'; base-uri 'none'")
        super().end_headers()

    def send(self, status, body, kind='application/json', headers=None):
        if not isinstance(body, bytes):
            body = json.dumps(body, allow_nan=False, separators=(',', ':')).encode()
        headers = dict(headers or {})
        if kind == 'application/json' and len(body) > 1000:
            if 'gzip' in self.headers.get('Accept-Encoding', ''):
                body = gzip.compress(body, compresslevel=1, mtime=0)
                headers['Content-Encoding'] = 'gzip'
            headers['Vary'] = 'Accept-Encoding'
        self.send_response(status)
        self.send_header('Content-Type', kind)
        if status != 204:
            self.send_header('Content-Length', str(len(body)))
        if status >= 400 and self.command == 'POST':
            self.close_connection = True
            self.send_header('Connection', 'close')
        for key, value in headers.items():
            self.send_header(key, value)
        self.end_headers()
        if body:
            try:
                self.wfile.write(body)
            except (BrokenPipeError, ConnectionResetError, TimeoutError):
                self.close_connection = True

    def do_GET(self):
        files = {'/': ('index.html', 'text/html; charset=utf-8'), '/app.js': ('app.js', 'text/javascript; charset=utf-8'), '/map.js': ('map.js', 'text/javascript; charset=utf-8'), '/style.css': ('style.css', 'text/css; charset=utf-8')}
        if self.path in files:
            name, kind = files[self.path]
            self.send(200, (ROOT / 'web' / name).read_bytes(), kind)
        elif self.path == '/api/telemetry':
            self.send(200, telemetry())
        elif self.path == '/api/layout':
            self.send(200, robot_geometry)
        elif self.path == '/api/map':
            map_id, tile = sample('map', math.inf)
            if tile is None:
                self.send(503, {'error': 'Waiting for SLAM map'})
            else:
                self.send(200, {'id': map_id, **tile})
        elif self.path.partition('?')[0] in ('/api/camera.jpg', '/api/camera-preview.jpg'):
            route, _, query = self.path.partition('?')
            if route.endswith('preview.jpg'):
                _, preview = sample('camera_preview')
                sample_id, frame = preview or (0, None)
            else:
                sample_id, frame = sample('camera')
            headers = {'X-Frame-Id': str(sample_id)}
            if frame is None:
                self.send(503, {'error': 'Waiting for camera'})
            elif query == f'after={sample_id}':
                self.send(204, b'', 'image/jpeg', headers)
            else:
                self.send(200, frame, 'image/jpeg', headers)
        elif self.path == '/api/drive/status':
            self.send(*botdrive('/status'))
        else:
            self.send(404, {'error': 'Not found'})

    def do_POST(self):
        if self.path in ('/internal/ros', '/internal/mapping'):
            if self.client_address[0] != '127.0.0.1' or self.headers.get('Authorization') != f'Bearer {ros_token}':
                self.send(403, {'error': 'ROS bridge authentication required'})
                return
            if self.path == '/internal/ros':
                record('ros', {'online': True, 'topics': ros_channels})
            else:
                try:
                    length = int(self.headers['Content-Length'])
                    if not 0 < length <= 2_000_000:
                        raise ValueError
                    data = json.loads(self.rfile.read(length))
                    pose = data['pose']
                    if pose is not None and (len(pose) != 3 or not all(math.isfinite(value) for value in pose)):
                        raise ValueError
                    if 'map' in data:
                        record('map', map_image(data['map']))
                    record('map_pose', {'pose': pose, 'wheels_online': bool(data['wheels_online'])})
                except (KeyError, TypeError, ValueError, binascii.Error, zlib.error):
                    self.send(400, {'error': 'Invalid map or pose'})
                    return
            self.send(204, b'')
            return

        action = self.path.removeprefix('/api/drive/')
        if action not in ('arm', 'cmd', 'stop', 'speed'):
            self.send(404, {'error': 'Not found'})
            return
        host = self.headers.get('Host', '')
        origin = self.headers.get('Origin', '')
        local_host = f'{self.request.getsockname()[0]}:{self.server.server_port}'
        if (origin != f'http://{host}'
                or (host != local_host and origin not in self.server.origins)
                or self.headers.get('X-DemoBot-Drive') != '1'
                or self.headers.get_content_type() != 'application/json'):
            self.send(403, {'error': 'Open the dashboard directly to drive'})
            return
        try:
            n = int(self.headers.get('Content-Length', 0))
            if not 0 < n <= 512:
                raise ValueError
            data = json.loads(self.rfile.read(n))
            if not isinstance(data, dict):
                raise ValueError
            source = data.get('id', '')
            pin = data.get('pin', '')
            if not isinstance(pin, str) or not isinstance(source, str) or not re.fullmatch(r'[a-z0-9]{8,12}', source):
                raise ValueError
            command = {'pin': pin, 'id': source}
            if action == 'cmd':
                for key in ('v', 'w'):
                    value = data[key]
                    if type(value) not in (float, int) or not math.isfinite(value) or abs(value) > 1:
                        raise ValueError
                    command[key] = value
                if abs(command['v']) + abs(command['w']) > 1.000001:
                    raise ValueError
            elif action == 'speed':
                level = data['level']
                if type(level) is not int or not 0 <= level <= 2:
                    raise ValueError
                command['level'] = level
        except (KeyError, TypeError, ValueError, OverflowError):
            self.send(400, {'error': 'Invalid drive request'})
            return

        with drive_lock:
            if action == 'arm':
                code, status = botdrive('/status')
                if code != 200 or not status['online'] or status['estop'] or status['fault']:
                    self.send(409, {'error': 'Drive unavailable'})
                    return
                if status['armed'] and not status['pin']:
                    self.send(200, status)
                    return
                if status['armed'] and status['pin']:
                    status_code, result = botdrive('/cmd', {**command, 'v': 0, 'w': 0})
                    self.send(status_code, result)
                    return
            self.send(*botdrive('/' + action, command))

    def log_message(self, _format, *args):
        pass

class DashboardServer(ThreadingHTTPServer):
    request_queue_size = 24

    networks = ()

    def get_request(self):
        connection, address = super().get_request()
        connection.settimeout(8)
        return connection, address

    def verify_request(self, connection, address):
        peer = ip_address(address[0])
        local = ip_address(connection.getsockname()[0])
        return not self.networks or any(peer in network and local in network for network in self.networks)

def main():
    global ros_token, ros_channels, robot_geometry
    parser = argparse.ArgumentParser()
    parser.add_argument('--listen', action='append', default=[])
    parser.add_argument('--origin', action='append', default=[])
    parser.add_argument('--network', action='append', type=ip_network, default=[])
    parser.add_argument('--port', type=int, default=8090)
    args = parser.parse_args()
    ros_token = (ROOT / 'ros-token').read_text().strip()
    ros_channels = list(json.loads((ROOT / 'ros-topics.json').read_text()).values())
    robot_geometry = json.loads((ROOT / 'geometry.json').read_text())
    servers = [DashboardServer((address, args.port), Handler) for address in (args.listen or ['127.0.0.1'])]
    for server in servers:
        server.origins = frozenset(args.origin)
        server.networks = tuple(args.network)
    with ThreadPoolExecutor(max_workers=len(servers) + 4) as pool:
        for collector in (camera, lidar, measure_environment):
            pool.submit(repeat, collector)
        pool.submit(watch_hardware)
        for server in servers:
            pool.submit(server.serve_forever)
        signal.signal(signal.SIGTERM, lambda *_: stop_event.set())
        signal.signal(signal.SIGINT, lambda *_: stop_event.set())
        stop_event.wait()
        for server in servers:
            server.shutdown()
            server.server_close()
        with lock:
            running = list(commands)
        for proc in running:
            if proc.poll() is None:
                proc.send_signal(signal.SIGINT)

if __name__ == '__main__':
    main()
