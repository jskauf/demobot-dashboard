"""DemoBot sensor collection and same-origin web interface."""

import argparse
import sys
from control_bus import ADDRESS, Service, profile, channel_delay
from motor_link import MotorLink
from battery_guard import BatteryGuard, home_target
from decision_slot import DRIVE_MAX_AGE
from correction_clock import FrameReview
import asyncio
from base64 import b64decode, b64encode
import binascii
from concurrent.futures import ThreadPoolExecutor
from collections import deque
import fcntl
import gzip
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from io import BytesIO
from ipaddress import ip_address, ip_network
import json
import math
from pathlib import Path
import re
import queue
import signal
import socket
import struct
import subprocess
import threading
import time
from urllib.error import HTTPError
from urllib.request import Request, urlopen
import zlib

from PIL import Image
from camera_profile import warm_up as warm_up_camera
from smbus2 import SMBus, i2c_msg

from drive_stream import PORT as DRIVE_STREAM_PORT, run_drive_stream
from sonar_schedule import (MAX_AGE as SONAR_MAX_AGE, SonarSchedule,
                            FIRST_CHECK, BUSY_RETRY, BUSY_TIMEOUT)
from map_library import MapLibrary
from lidar_rates import ScanRate, stable_pose
from lidar_motion import motion_window, midpoint_odom, missed_odometry
from map_sweep import MapSweep, NeedsSeed
from route_service import RouteService
from route_localization import RouteLocalization
from home_scan import parked_view
from voice_service import VoiceService
from person_detector import People
from uwb import Ranges
from perception import Inputs
from follow_service import FollowService, BearingFeed
from follow_grid import crop_grid, clear_pivot, FollowWindows
from floor_occupancy import LiveFloor
from floor_updates import Edits
from floor_revision import revise_floor, enqueue_frame
from sprayer_service import SprayerService, drive_block
from control_timing import CpuLoad, DriveSnapshots, POSE_PERIOD, next_slot

ROOT = Path(__file__).resolve().parent
CAMERA = '/dev/v4l/by-id/usb-Arducam_Technology_Co.__Ltd._Arducam_1080P_Low_Light_UC684-video-index0'
CAMERA_SIZE = (1280, 720)
DRIVING_CAMERA_SIZE = (640, 360)
SLOW_CAMERA_SIZE = (320, 180)
LIDAR_PORT = '/dev/serial/by-id/usb-Silicon_Labs_CP2102N_USB_to_UART_Bridge_Controller_c0778d14b9d5ef11b3e4694b49d2c684-if00-port0'
LIDAR_CAPTURE = ROOT / 'lidar_capture'
TEMP_TYPE = Path('/sys/class/thermal/thermal_zone0/type')
channels = range(5)
SONAR_STOP_CM = 10
sonar_stops = set()
sonar_blocked_channel = None
last_web_motion = (0.0, 0.0, 0.0)
drive_turn_gain = 0.6
lock = threading.RLock()
drive_lock = threading.RLock()
drive_snapshots = DriveSnapshots()
battery = BatteryGuard()
sensor_update = threading.Condition(lock)
sensor_revision = 0
scan_received = threading.Event()
live_floor = LiveFloor()
floor_frames = queue.Queue(maxsize=1)
empty_floor = Edits()
floor_edits = empty_floor
pose_history = deque(maxlen=math.ceil(.6 / POSE_PERIOD))  # Preserve the LiDAR alignment window.
frame_review = FrameReview()
route_localization = RouteLocalization()
home_history = deque(maxlen=12)
routes = RouteService(ROOT, drive_lock, lambda ticket: settled_sample(ticket),
                      lambda ticket: home_view(ticket))
motor_link = MotorLink()
trajectory_until = 0.
voice = VoiceService(
    ROOT, drive_lock, routes, lambda *args: botdrive(*args),
    lambda: (telemetry(), sample('map', math.inf), robot_geometry),
    lambda command: forward_motion(command, voice_ack=True),
    lambda: (map_reset['ticket'], map_reset['pending'] or map_library.blocked or map_library.wall_conflict or map_library.waiting_after_save),
    spin_inputs=lambda: voice_turn_inputs(),
    move_inputs=lambda: voice_move_inputs(),
)
people = People()
uwb = Ranges()
inputs = Inputs()
stop_event = threading.Event()
ros_token = ''
ros_channels = []
robot_geometry = {}
map_reset = {'ticket': 0, 'pending': False, 'error': None, 'started': 0.0}
bulk_revision = 0
samples = {}
camera_times = {}
prepared_points = None

def frame_people(frame_id, jpeg, *, bearing_only=False):
    cached = bearings.for_video(frame_id)
    if cached is not None:
        return cached
    with lock:
        captured = camera_times.get(frame_id)
    if not captured:
        return b'null'
    return people.boxes(jpeg, frame_id=frame_id, captured_ms=captured, bearing_only=bearing_only)

commands = {}
sequence = 0

def invalidate_decision(source='reset'):
    # Called under the sample lock, before the input changes. The producer
    # must acquire this lock to capture inputs, so it sees the whole update.
    slot = routes.decision_slot
    if slot:
        active = routes.proc is not None and not routes.cancelled and not routes.state.get('voiceMove')
        slot.invalidate(source, refresh=active and source != 'reset')


def record(key, value, *, odom_gap=(), pose_writer=None):
    global sequence, sensor_revision, prepared_points
    # Published sweeps are immutable. Pre-encode each sweep once, outside
    # the sample lock. The live anchor, safety state and ages stay uncached.
    if key=='lidar' and value and value.get('points'):
        pts = value['points']
        prepared = (pts, json.dumps(pts,separators=(',',':'),allow_nan=False).encode())
    else:
        prepared = None
    with lock:
        stamp = time.monotonic()
        if (key == 'drive_status' and routes.decision_slot and routes.proc is not None
                and not routes.cancelled and not routes.state.get('voiceMove') and not map_reset['pending']):
            routes.decision_slot.publish_drive(value, map_reset['ticket'], stamp)
        elif (key.startswith('ultrasonic_') and key != 'ultrasonic_stop'
              and routes.decision_slot and routes.proc is not None and not routes.cancelled
              and not routes.state.get('voiceMove') and not map_reset['pending']):
            routes.decision_slot.publish_sonar(samples, channels, key, (sequence+1, stamp, value),
                                               map_reset['ticket'])
        elif key == 'map_pose' and pose_writer is not None and pose_writer is routes.decision_slot:
            pose_writer.invalidate('map_pose', refresh=True, inline=True)
        elif key in ('map', 'map_pose', 'trajectory', 'drive_status', 'ros', 'lidar') or key.startswith('ultrasonic_'):
            invalidate_decision(key)
        sequence += 1
        samples[key] = (sequence, stamp, value)
        if key == 'lidar' or key.startswith('ultrasonic_'):
            sensor_revision = sequence
            sensor_update.notify_all()
        if key == 'lidar':
            prepared_points = prepared
            if map_reset['pending']:
                home_history.clear()
            else:
                # Retain only references. No point processing in the reader or controller.
                home_history.append((map_reset['ticket'], value, sample('drive_status', .25)[1],
                                     sample('map_pose', .45)[1]))
        elif key == 'drive_status' and (not value or not value.get('online') or value.get('rpm') != [0, 0]):
            home_history.clear()
        elif key == 'map_pose':
            history_item = dict(value, _missed_odometry=odom_gap) if odom_gap else value
            pose_history.append((map_reset['ticket'],history_item))
        if key == 'camera':
            camera_times[sequence] = time.time_ns() // 1_000_000
            if len(camera_times)>24:
                del camera_times[next(iter(camera_times))]
        published = sequence
    # The sample and all history are complete. Wake the readers after
    # releasing the sensor lock, so they never queue behind notification.
    if key == 'lidar':
        scan_received.set()
    if key in ('lidar', 'map_pose'):
        live_floor.changed.set()
    return published

def sample(key, maximum_age=3):
    start = time.monotonic_ns() if profile.active else None
    with lock:
        if start is not None:
            profile.lock_ns += time.monotonic_ns()-start
        sample_id, stamp, value = samples.get(key, (0, 0, None))
    if value is not None and time.monotonic() - stamp <= maximum_age:
        return sample_id, value
    return 0, None

def settled_sample(ticket):
    with lock:
        if map_reset['pending'] or map_reset['ticket'] != ticket:
            return None
        _, pose = sample('map_pose', .45)
        _, drive = sample('drive_status', .25)
    now = time.time()*1000
    if (pose and drive and drive.get('online') and drive.get('rpm') == [0,0]
            and pose.get('wheels_online') and -30 <= now-(drive.get('rpm_stamp_ms') or 0) < 250
            and all(-30 <= now-(pose.get(k) or 0) < 450 for k in ('pose_stamp_ms','odom_stamp_ms'))):
        return pose

def home_view(ticket):
    with lock:
        if ticket is None:
            ticket = map_reset['ticket']
        if not settled_sample(ticket):
            return None
        rows = tuple(home_history)
    return parked_view(rows, ticket, time.time(), robot_geometry)

def map_snapshot():
    with lock:
        _, base = sample('source_grid', math.inf)
        tile = base['tile'] if base else sample('map', math.inf)[1]
        _, pose = sample('map_pose', .75)
        scan_id, scan = sample('lidar', .6)
    return tile, pose or {}, {**(scan or {}), 'id': scan_id}, robot_geometry

def map_parked(action):
    if follow.session:
        return 'Stop following first'
    if map_reset['pending']:
        return 'Wait for the map reset'
    if routes.proc is not None:
        return 'Wait for the waypoint route to finish'
    _, drive = sample('drive_status', .75)
    if not drive or not drive.get('online') or not 0 <= time.time()*1000 - (drive.get('rpm_stamp_ms') or 0) <= 900:
        return 'Waiting for fresh wheel speeds'
    if drive.get('rpm') != [0, 0]:
        return 'Park the robot before saving or loading a map'
    if action == 'save':
        # Called while holding drive_lock. The cached stream may predate
        # a just-acknowledged arm, so confirm against the motor service.
        if voice.status()['enabled'] or sweep.key:
            return 'Stop voice control and scanning before saving'
        if drive.get('armed') is not False or drive.get('driver') or drive.get('follow_active'):
            return 'Press Stop to disarm before saving the map'
        code, live = botdrive('/status')
        if (code != 200 or not live.get('online') or live.get('armed') is not False or
                live.get('driver') or live.get('follow_active') or live.get('rpm') != [0,0] or
                not -.05 <= time.time() - (live.get('rpm_stamp_ms') or 0)/1000 <= .9):
            return 'Wait for a parked, disarmed drive before saving'
    if action == 'load' and drive.get('armed'):
        return 'Press Stop to disarm the drive before loading a map'
    return ''

def invalidate_loaded_map(edits=empty_floor):
    global bulk_revision, floor_edits
    with lock:
        invalidate_decision()
        floor_edits = edits
        for key in ('map', 'map_pose', 'trajectory', 'follow_grid', 'source_grid'):
            samples.pop(key, None)
        map_reset.update(ticket=map_reset['ticket'] + 1, pending=False, error=None)
        bulk_revision = 0

def map_restarted():
    with drive_lock:
        sweep.cancel()
        follow.stop('ROS mapping restarted')
        voice.cancel('ROS mapping restarted')
        routes.stop('ROS mapping restarted', block_zero=True)
        invalidate_loaded_map()

map_library = MapLibrary(Path.home()/'demobot-maps'/'library', drive_lock, map_snapshot, map_parked,
                         invalidate_loaded_map, map_restarted)

def capture_floor(tile):
    with lock:
        base = sample('source_grid', math.inf)[1]
        current = sample('map', math.inf)[1]
        edits = floor_edits
        if base is None or base['tile'] is not tile or current is None:
            raise RuntimeError('Floor changed during save, retry when parked')
    return current, edits.dump() if len(edits.hit) or len(edits.clear) else None

def restore_floor(path):
    saved = path / 'observations.json'
    edits = Edits.load(json.loads(saved.read_text())) if saved.is_file() else empty_floor
    return lambda: invalidate_loaded_map(edits)

map_library.capture_floor = capture_floor
map_library.restore_floor = restore_floor

def suspend_for_position():
    # Called with drive_lock held. Manual takeover is independent of the map.
    if not (follow.session or routes.proc is not None or voice.status()['enabled']):
        return
    reason = 'Position drift confirmed · verifying map'
    follow.stop(reason)
    voice.cancel(reason, forget_arm=True)
    routes.stop(reason, block_zero=True)
    code, _ = botdrive('/stop', {})
    if code != 200:
        print('Live localization: waiting for confirmed stop',flush=True)


def localization_snapshot():
    from drift_review import at_scan_time
    with lock:
        tile, packet, scan, geometry = map_snapshot()
        history = [p for ticket,p in pose_history if ticket == map_reset['ticket']]
    if scan.get('stamp'):
        packet = at_scan_time(packet,history,scan['stamp'],scan.get('period') if scan.get('slot_count') else None)
    return tile,packet,scan,geometry


def floor_snapshot(last_scan):
    """One aligned frame per revolution. Never hold the sensor lock for IPC."""
    from drift_review import at_scan_time
    with lock:
        sid, sweep = sample('lidar', .25)
        _, pose = sample('map_pose', .25)
        ticket = map_reset['ticket']
        if not sid or sid == last_scan or not pose or map_reset['pending']:
            return None
        history = [p for epoch, p in pose_history if epoch == ticket]
    stamp = sweep['stamp']
    target = round(stamp*1000)
    aligned = at_scan_time(pose, history, stamp, sweep.get('period') if sweep.get('slot_count') else None)
    if (aligned.get('pose_stamp_ms') != target or aligned.get('odom_stamp_ms') != target
            or not aligned.get('wheels_online') or not aligned.get('odom_pose') or not aligned.get('pose')):
        return None
    # The durable grid has its own consumer. Never block the live obstacle
    # reader, and never classify the same revolution as two observations.
    enqueue_frame(sys.modules[__name__], ticket, sweep, aligned['pose'])
    return dict(clock_ms=round(time.time()*1000), lidar=dict(id=sid, stamp=stamp, points=sweep['points']),
                mapping=dict(reset=dict(ticket=ticket, pending=False), wheels_online=True,
                             pose_stamp_ms=target, odom_stamp_ms=target, odom_pose=aligned['odom_pose']))


def start_localization():
    from position_worker import PositionMonitor
    from position_guard import PositionGuard
    guard = PositionGuard(map_library, lambda: None if map_reset['pending'] else map_reset['ticket'],
                          suspend_for_position, stop_event)
    monitor = PositionMonitor(guard.context,localization_snapshot,map_library.reference_preview,
                           guard.report, scan_event=scan_received, extension_loader=map_library.extension_preview,
                           preview_loader=map_library.preview)
    map_library.freeze_extension = monitor.freeze_extension
    monitor.start(stop_event)


def voice_move_inputs():
    check = map_library.position_status
    if stop_event.is_set() or sweep.key or follow.session:
        raise NeedsSeed('Another controller is active')
    if map_library.blocked or not map_library.active_id or map_library.operation['state']=='working' or map_reset['pending']:
        raise NeedsSeed('Wait for map verification')
    if not check or not -.02 <= time.time()-(check.get('stamp') or 0) <= .65:
        raise NeedsSeed('Waiting for fresh LiDAR')
    if check.get('drift') or not (check.get('state')=='agree' or
            (check.get('state')=='uncertain' and check.get('stationarySupport'))):
        raise NeedsSeed('LiDAR position uncertain · check the saved map')
    if sonar_stops:
        raise NeedsSeed('Ultrasonic stop · check clearance')
    if not scan_speed_ok or abs(drive_turn_gain-.6)>1e-6:
        raise NeedsSeed('Check Slow drive settings')
    return telemetry(), sample('map', math.inf), robot_geometry


def voice_turn_inputs():
    if (stop_event.is_set() or sweep.key or map_library.blocked
            or routes.proc is not None or sonar_stops or abs(drive_turn_gain-.6) > 1e-6
            or not voice_turn_speed_ok):
        raise NeedsSeed('Check drive settings, route and map')
    for channel in channels:
        if not sample(f'ultrasonic_{channel}', SONAR_MAX_AGE)[1]:
            raise NeedsSeed('Waiting for fresh distance readings')
    with lock:
        return telemetry(), sample('map', math.inf), robot_geometry, sample('gyro', .15)[1]


def sweep_inputs():
    if (stop_event.is_set() or not map_library.loading or routes.proc is not None
            or voice.status()['enabled'] or sonar_stops or abs(drive_turn_gain-.6) > 1e-6
            or not scan_speed_ok):
        raise NeedsSeed('Scan unavailable. Check drive settings, route and voice control.')
    for channel in channels:
        if not sample(f'ultrasonic_{channel}', SONAR_MAX_AGE)[1]:
            raise NeedsSeed('Waiting for fresh distance readings')
    return telemetry(),sample('gyro',.15)[1],robot_geometry

sweep = MapSweep(drive_lock, sweep_inputs, lambda *args: botdrive(*args),
                 lambda owner,w: forward_motion({'id':owner,'v':0,'w':w},spin=True),
                 map_library.operation_update)
map_library.sweep = sweep
voice_turn_speed_ok = scan_speed_ok = False

def hardware_process(key, args):
    proc = subprocess.Popen(args, stdout=subprocess.PIPE,
                            stdin=subprocess.PIPE if key=='lidar' and args[-1] in ('--adaptive','--c1-rpm') else None)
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
    # Native UVC MJPEG goes directly to the detector. Validate the first
    # image before publishing. Fall back for devices with nonstandard JPEG.
    for fps, copy in ((30, True), (20, True), (20, False), (15, False)):
        if stop_event.is_set():
            break
        try:
            # One broken pipe can follow a USB glitch. Retry the preferred
            # format once, but still fall back on persistent failure.
            if capture_frames(fps, copy) and not stop_event.wait(.15):
                capture_frames(fps, copy)
        except (ValueError, OSError) as exc:
            print(f'Camera {fps} fps, native={copy}: {exc}', flush=True)


def capture_frames(fps, copy):
    codec = ['-c:v','copy'] if copy else ['-q:v','10','-threads','2']
    proc = hardware_process('camera', [
        'ffmpeg', '-nostdin', '-loglevel', 'error', '-f', 'v4l2', '-input_format', 'mjpeg',
        '-video_size', '%dx%d' % CAMERA_SIZE, '-framerate', str(fps), '-i', CAMERA, *codec,
        '-flush_packets', '1', '-f', 'mpjpeg', 'pipe:1',
    ])
    verified = False
    bad_frames = deque(maxlen=3)
    cancelled = threading.Event()
    setup = None
    try:
        while not stop_event.is_set():
            line = proc.stdout.readline()
            if not line:
                return verified
            if not line.lower().startswith(b'content-length:'):
                continue
            length = int(line.split(b':', 1)[1])
            if not 0 < length < 990_000:
                raise ValueError('Camera frame exceeds detector input limit')
            while (separator := proc.stdout.readline()) not in (b'\r\n', b'\n'):
                if not separator:
                    return verified
            frame = proc.stdout.read(length)
            if len(frame) != length:
                return verified  # EOF in the body. The pipe cannot resynchronize.
            # The Arducam pads to a USB boundary after the JPEG end marker.
            # A bad, length-delimited part does not invalidate the next one.
            valid = frame.startswith(b'\xff\xd8') and b'\xff\xd9' in frame[-32:]
            if valid and not verified:
                try:
                    with Image.open(BytesIO(frame)) as source:
                        if source.size != CAMERA_SIZE or source.format != 'JPEG':
                            raise ValueError('Unexpected camera format')
                        source.load()
                except OSError:
                    valid = False
            if not valid:
                now = time.monotonic()
                bad_frames.append(now)
                if len(bad_frames) == bad_frames.maxlen and now - bad_frames[0] <= 2.:
                    raise ValueError('Repeated incomplete MJPEG frames')
                print(f'Camera {fps} fps: dropped malformed JPEG', flush=True)
                continue
            if not verified:
                verified = True
                print(f'Camera {fps} fps, native={copy}', flush=True)
            record('camera', frame)
            if setup is None:
                setup = threading.Thread(target=warm_up_camera, args=(CAMERA, sample, cancelled),
                                         name='camera-startup', daemon=True)
                setup.start()
    finally:
        cancelled.set()
        if setup is not None:
            setup.join()
        close_process(proc)


preview_lock = threading.Lock()
def camera_preview():
    # Driving previews are only needed by connected display clients. Keep
    # image work outside the capture path and the global sample lock.
    with preview_lock:
        frame_id, frame = sample('camera')
        if not frame:
            return 0, None
        _, cached = sample('camera_preview')
        if cached and cached[0] == frame_id:
            return cached
        try:
            with Image.open(BytesIO(frame)) as source:
                source.draft('RGB', DRIVING_CAMERA_SIZE)
                preview = source.resize(DRIVING_CAMERA_SIZE, Image.Resampling.BILINEAR)
                output = BytesIO()
                preview.save(output, format='JPEG', quality=52)
            result = (frame_id, output.getvalue())
            record('camera_preview', result)
            return result
        except (ValueError, OSError):
            return 0, None


def parked_display(frame):
    # Copying native UVC JPEGs saves compute and latency in the detector, but
    # can triple bandwidth in the browser. Repack only large parked previews,
    # at display cadence. Never modify the frame used for ROS or detection.
    if len(frame) <= 60_000:
        return frame
    try:
        with Image.open(BytesIO(frame)) as source:
            output = BytesIO()
            source.save(output, format='JPEG', quality=52, subsampling=2)
            return output.getvalue() if output.tell() < len(frame) else frame
    except (OSError, ValueError):
        return frame


def lidar():
    policy = ScanRate.load(ROOT)
    adaptive = bool(policy.allowed)
    flag = '--c1-rpm' if policy.c1 else '--adaptive'
    proc = hardware_process('lidar', [str(LIDAR_CAPTURE), LIDAR_PORT] + ([flag] if adaptive else []))
    # The C1 cap faces down. Convert SDK angles once to clockwise bearings viewed from above.
    direction = -1 if robot_geometry['lidar']['inverted'] else 1
    previous_start = None
    node = struct.Struct('<HIBB')
    try:
        if adaptive and policy.c1:
            if proc.stdout.readline() != b'C1-RPM 1\n':
                print('C1 RPM unavailable, continuing at native rate', flush=True)
                policy.allowed.clear()
                adaptive = False
        for header in proc.stdout:
            first_us, count = map(int, header.split())
            if not 0 < count <= 8192:
                return
            frame = proc.stdout.read(count * node.size)
            if len(frame) != count * node.size:
                return
            start = first_us / 1_000_000
            period = math.nan if previous_start is None else start - previous_start
            previous_start = start
            measured_period = period
            if not .06 <= period <= .14:
                # A gap is not one long sweep. Use a nominal midpoint.
                period = .1
            midpoint = start + period / 2
            wall_midpoint = time.time() + (midpoint - time.monotonic())
            points = []
            slots = []
            for slot, (angle_q14, distance_q2, quality, _) in enumerate(node.iter_unpack(frame)):
                distance = distance_q2 / 4000
                if .05 <= distance <= 12 and quality >> 2:
                    bearing = (direction * angle_q14 * 90 / 16384) % 360
                    points.append([round(bearing, 2) % 360, distance, quality >> 2])
                    slots.append(slot)
            if adaptive:
                _,drive = sample('drive_status', .35)
                was_failed = policy.failed
                change = policy.update(time.monotonic(), time.time()*1000, drive,
                                       measured_period if points else math.nan)
                if change:
                    proc.stdin.write(change)
                    proc.stdin.flush()
                    print('LiDAR target RPM', policy.rpm, 'retry', policy.retries, flush=True)
                if policy.failed and not was_failed:
                    print('LiDAR nominal rate unconfirmed, disabled switching', flush=True)
            record('lidar', {'points': points, 'stamp': wall_midpoint, 'period': period,
                             'slots':slots, 'slot_count':count if period == measured_period else None,
                             'targetRpm':policy.rpm if adaptive else None,
                             'measuredRpm':policy.measured, 'rateVerified':policy.verified,
                             'rateRetries':policy.retries, 'adaptive':sorted(policy.allowed)})
    finally:
        close_process(proc)

def select_sonar(bus, channel):
    mask = 1 << channel
    bus.write_byte(0x70, mask)
    if bus.read_byte(0x70) != mask:
        raise OSError('Sonar mux readback failed')

def read_range(bus, channel):
    select_sonar(bus, channel)
    bus.i2c_rdwr(i2c_msg.write(0x57, [1]))
    started = time.monotonic()
    if stop_event.wait(FIRST_CHECK):
        return None
    # The selected module can hold SDA low, especially on a missed echo.
    # Keep the exact same branch selected until the mux responds correctly.
    mask = 1 << channel
    while True:
        selected = bus.read_byte(0x70)
        if time.monotonic() - started >= BUSY_TIMEOUT:
            raise OSError('Sonar mux stayed busy')
        if selected == mask:
            break
        if stop_event.wait(BUSY_RETRY):
            return None
    message = i2c_msg.read(0x57, 3)
    bus.i2c_rdwr(message)
    if bus.read_byte(0x70) != mask:
        raise OSError('Sonar bus unavailable during read')
    raw = int.from_bytes(bytes(message), 'big')
    distance = raw / 1_000_000
    if distance == 0:
        return {'state': 'no_echo', 'meters': None}
    if not .02 <= distance <= 4.5:
        return {'state': 'out_of_range', 'meters': None,
                'limit': 'near' if distance < .02 else 'far', 'raw_um': raw}
    return {'state': 'live', 'meters': distance}

def close_echo(reading):
    return reading is not None and (reading.get('limit') == 'near' or
        reading['state'] == 'live' and reading['meters'] <= SONAR_STOP_CM / 100)

def blocking_sonar(linear, yaw_rate):
    if not sonar_stops or (linear == 0 and yaw_rate == 0):
        return None
    for sensor in robot_geometry['ultrasonic']:
        channel = sensor['channel']
        if channel not in sonar_stops:
            continue
        # Sensor-face velocity in the robot frame (x forward, y left).
        vx = linear - yaw_rate * sensor['y']
        vy = yaw_rate * sensor['x']
        bearing = math.radians(sensor['yaw_deg'])
        if vx * math.cos(bearing) + vy * math.sin(bearing) >= -1e-9:
            return channel
    return None

def report_sonar(channel):
    global sonar_blocked_channel
    if channel != sonar_blocked_channel:
        sonar_blocked_channel = channel
        reason = (f'Ultrasonic stop · sensor {channel + 1} within {SONAR_STOP_CM} cm'
                  if channel is not None else '')
        record('ultrasonic_stop', reason)

def stop_approach(status):
    global last_web_motion
    stamp, linear, yaw = last_web_motion
    channel = blocking_sonar(linear, yaw) if time.monotonic() - stamp <= .5 else None
    if channel is None and status and status.get('armed'):
        left, right = status['rpm']
        # Both velocities have the same positive wheel-speed scale, so only their sign matters.
        channel = blocking_sonar((left + right) / 2, (right - left) / robot_geometry['wheel_track_m'])
    if channel is not None:
        report_sonar(channel)
        code, _ = botdrive('/stop', {})
        if code == 200:
            voice.cancel('Ultrasonic stop', forget_arm=True)
            routes.stop(f'Ultrasonic stop · sensor {channel + 1} within {SONAR_STOP_CM} cm', block_zero=True)
            last_web_motion = (0.0, 0.0, 0.0)

def check_sonar_stop(bus, channel, reading):
    if close_echo(reading) and channel not in sonar_stops:
        # Confirm on the same transducer immediately, before polling the next one.
        try:
            second = read_range(bus, channel)
        except OSError:
            # A failed confirmation must not discard the first close echo.
            second = None
        # A missing or too-near echo cannot demonstrate clearance.
        if second and (second['state'] == 'live' or second.get('limit') == 'near'):
            reading = second
    if reading is None or reading['state'] == 'unavailable':
        return reading
    if channel in sonar_stops and reading['state'] != 'live':
        return reading
    close = close_echo(reading)
    if close != (channel in sonar_stops):
        with drive_lock:
            if close:
                sonar_stops.add(channel)
            else:
                sonar_stops.discard(channel)
            if sonar_blocked_channel not in sonar_stops:
                report_sonar(None)
            if close:
                stop_approach(sample('drive_status', .5)[1])
    return reading

def measure_ranges():
    schedule = SonarSchedule()

    def poll(bus, channel):
        started = time.monotonic()
        try:
            reading = check_sonar_stop(bus, channel, read_range(bus, channel))
        except OSError:
            reading = {'state': 'unavailable', 'reason': 'i2c', 'meters': None}
            stop_event.wait(.12)
        if reading is not None:
            record(f'ultrasonic_{channel}', reading)
            schedule.complete(channel, started, time.monotonic(), reading)

    with SMBus(3) as bus:
        fcntl.flock(bus.fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        try:
            while not stop_event.is_set():
                for channel in schedule.sweep():
                    if stop_event.is_set():
                        return
                    poll(bus, channel)
                extra = schedule.extra_channel(
                    time.monotonic(), last_web_motion, sample('drive_status', .5)[1],
                    sonar_stops, robot_geometry.get('wheel_track_m'))
                if extra is not None and not stop_event.is_set():
                    poll(bus, extra)
        finally:
            bus.write_byte(0x70, 0)

def measure_imu():
    address = 0x69
    with SMBus(1) as bus:
        if bus.read_byte_data(address, 0x75) != 0x11:
            raise OSError('ICM-20600 unavailable')
        original_power = bus.read_byte_data(address, 0x6b)
        bus.write_byte_data(address, 0x6b, original_power & ~0x48)
        try:
            stop_event.wait(.1)
            scale = (131., 65.5, 32.8, 16.4)[(bus.read_byte_data(address, 0x1b) >> 3) & 3]
            last_time = time.monotonic()
            epoch = last_time
            yaw = bias = 0.
            next_temp = 0.
            while not stop_event.is_set():
                now = time.monotonic()
                raw = bytes(bus.read_i2c_block_data(address, 0x3b, 14))
                ax, ay, az, temp, gx, gy, gz = struct.unpack('>7h', raw)
                gravity = math.sqrt(ax * ax + ay * ay + az * az)
                if gravity < 100:
                    raise OSError('Invalid IMU gravity vector')
                # Projection gives positive CCW about physical up regardless of board mounting.
                speed = math.radians((gx * ax + gy * ay + gz * az) / (gravity * scale))
                dt = min(.1, now - last_time)
                last_time = now
                _, drive = sample('drive_status', .5)
                if drive and drive.get('online') and drive.get('rpm') == [0, 0] and abs(speed) < .035:
                    bias += (speed - bias) * min(1., dt / 1.5)
                rate = speed - bias
                yaw += rate * dt
                record('gyro', {'epoch': epoch, 'stamp': now, 'yaw': yaw, 'rate': rate})
                if now >= next_temp:
                    record('imu', 25 + temp / 326.8)
                    next_temp = now + 1
                stop_event.wait(max(0, now + .02 - time.monotonic()))
        finally:
            bus.write_byte_data(address, 0x6b, original_power)

def measure_temperatures():
    while not stop_event.is_set():
        try:
            if TEMP_TYPE.read_text().strip() == 'cpu-thermal':
                celsius = int(TEMP_TYPE.with_name('temp').read_text()) / 1000
                record('cpu', celsius)
        except (OSError, ValueError):
            pass
        stop_event.wait(1)

def repeat(collector):
    while not stop_event.is_set():
        try:
            collector()
        except (OSError, ValueError) as error:
            print(f'{collector.__name__}: {error}', flush=True)
        stop_event.wait(2)

def watch_hardware():
    meter = CpuLoad()
    while not stop_event.wait(1):
        try:
            with open('/proc/stat') as counters:
                load = meter.update(counters,time.monotonic(),time.process_time(),time.time_ns()//1_000_000)
            if load is not None:
                load.update(channel_delay())
                if routes.decision_slot:
                    load.update(routes.decision_slot.metrics())
                record('route_load',load)
        except (OSError,ValueError):
            pass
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

def sprayer_interlock():
    if (stop_event.is_set() or sweep.key or routes.proc is not None or
            follow.session or map_reset['pending'] or map_library.loading):
        return 'Wait for an idle dashboard'
    drive = sample('drive_status', .25)[1]
    reason = drive_block(drive, time.time_ns()//1_000_000)
    if not reason and drive.get('pin') != bool(sprayer.pin):
        return 'Check drive PIN configuration'
    return reason


sprayer = SprayerService(sprayer_interlock)


def botdrive(path, data=None):
    if path in ('/arm', '/stop'):
        sprayer.stop()
    issued = time.monotonic()
    try:
        if path in ('/cmd', '/status'):
            if path == '/cmd' and (data.get('v') or data.get('w')):
                current = sample('drive_status',.55)[1] or {}
                if current.get('web_arm_session') and 'arm_session' not in data:
                    data = dict(data, arm_session=current['web_arm_session'])
            code,status = motor_link.call(path,data)
            if code != 200:
                return code, {'error':'Incorrect drive PIN' if code==403 else 'Drive request rejected'}
        else:
            request = Request(f'http://127.0.0.1{path}')
            if data is not None:
                request.add_header('Content-Type', 'application/json')
                request.data = json.dumps(data).encode()
            with urlopen(request, timeout=.3) as result:
                status,code = json.load(result),result.status
        reply = {key: status[key] for key in (
            'drive_generation', 'drive_seq', 'drive_skipped_slots', 'drive_ticks', 'rpm_mono_ms', 'odom_rpm',
            'wheel_target_hz', 'wheel_armed_hz', 'wheel_overruns',
            'armed', 'online', 'estop', 'fault', 'volts', 'volts_mono_ms', 'volts_sample_id',
            'battery', 'battery_braked', 'level', 'levels',
            'message', 'web_arm_session', 'driver', 'rpm', 'rpm_stamp_ms', 'rpm_sample_id', 'remote', 'pin', 'mine', 'follow_active', 'follow_capable',
        ) if key in status}
        if code == 200:
            before_lock = time.monotonic_ns() if profile.active else None
            with lock:
                if before_lock is not None:
                    profile.lock_ns += time.monotonic_ns()-before_lock
                fresh = drive_snapshots.accept(reply, issued, time.monotonic(), time.time_ns()//1_000_000)
                if fresh is not None:
                    record('drive_status', fresh)
        return code, reply
    except HTTPError as error:
        return error.code, {'error': 'Incorrect drive PIN' if error.code == 403 else 'Drive request rejected'}
    except (OSError, ValueError):
        return 503, {'error': 'Drive service unreachable'}


def follow_interlock():
    if stop_event.is_set() or sweep.key or map_library.blocked or map_reset['pending']:
        return 'Verify map position'
    if routes.proc is not None or voice.status()['enabled']:
        return 'Another mode controls the drive'
    if not voice_turn_speed_ok or abs(drive_turn_gain-.6)>1e-6:
        return 'Verify Medium drive profile'
    if sonar_stops:
        return 'Ultrasonic stop'
    return ''

def camera_source():
    with lock:
        frame,jpeg = sample('camera',.22)
        times = tuple(camera_times.values())[-10:]
        stamp = camera_times.get(frame)
    # Use raw camera arrivals, independent of inference rate and browser FPS.
    periods = sorted(b-a for a,b in zip(times,times[1:]) if 20<=b-a<=80)
    period = periods[len(periods)//2] if len(periods)>=4 else None
    return frame,jpeg,stamp,period

_follow_window = threading.local()

def follow_crop(raw,pose,ticket):
    windows=(follow.session or {}).get('windows')
    if windows:
        windows.offer(raw,pose,ticket)
        return windows.window(raw,pose,ticket)
    return crop_grid(raw,pose)

def follow_snapshot(previous):
    # Read the working occupancy cells at the same revision as the pose.
    # Neither rendering nor a browser map transfer is required.
    sensors,raw = telemetry(follow_capture=True)
    revision = sensors['mapping']['id']
    pose = sensors['mapping']['pose']
    ticket = sensors['mapping']['reset']['ticket']
    grid = None
    window = getattr(_follow_window, 'last', None)
    if (raw and raw['id']==revision and pose and
            (previous!=revision or window is None or window[0]!=revision or
             math.dist(pose[:2],window[1]) >= window[2])):
        grid = follow_crop(raw,pose,ticket)
        _follow_window.last = (revision,grid['crop_center'],grid['crop_radius'])
    elif raw and raw['id']==revision and pose and (windows:=(follow.session or {}).get('windows')):
        windows.offer(raw,pose,ticket)
    # Both readings must belong to the same private perception packet.
    observation = inputs.observation()
    radio,bearing = inputs.follow_pair(observation)
    # No operator credentials go into the planner or its diagnostic events.
    drive = sensors['drive']
    if drive:
        sensors['drive'] = {k:drive.get(k) for k in ('armed','online','level','fault','estop',
            'rpm','rpm_stamp_ms','rpm_sample_id')}
    return dict(sensors=sensors,layout=robot_geometry,radio=radio,grid=grid,_bearing=bearing)

def latest_follow_grid(snapshot):
    # A bulk-only revision can arrive between snapshot and motor dispatch.
    # Revalidate the same command only when its pose and scan are still current.
    m = snapshot['mapping']
    with lock:
        revision = sample('map',math.inf)[0]
        if revision == m['id']:
            return None
        _,raw = sample('follow_grid',math.inf)
        _,pose = sample('map_pose',.75)
        if (not raw or raw['id']!=revision or not pose or not pose.get('wheels_online')
                or pose.get('pose')!=m['pose'] or sample('lidar')[0]!=snapshot['lidar']['id']
                or map_reset['ticket']!=m['reset']['ticket'] or map_reset['pending']):
            return False
    return follow_crop(raw,m['pose'],m['reset']['ticket'])

def send_follow(command, revision, ticket):
    # Never renew a grant covering an old map after a grid update.
    if (command['v'] or command['w']) and (sample('map',math.inf)[0]!=revision
            or map_reset['ticket']!=ticket or follow_interlock()):
        code, ack = forward_motion({**command,'v':0,'w':0}, following=True)
        return code, {**ack, 'held_for_grid':True}
    return forward_motion(command, following=True)

bearings = BearingFeed(camera_source, people)
follow = FollowService(ROOT, drive_lock, botdrive, send_follow, follow_snapshot, follow_interlock, inputs,
                       latest_grid=latest_follow_grid,windows=FollowWindows)

def forward_motion(data, route_token=None, *, voice_ack=False, spin=False, following=False, battery_home=False):
    global last_web_motion
    with drive_lock:
        moving = bool(data['v'] or data['w'])
        if moving and map_library.saving:
            return 409, {'error':'Map save in progress · wait until it finishes'}
        if following:
            if not follow.session or data.get('follow')!=follow.session['token'] or follow_interlock():
                return 409, {'error':'Follow was revoked'}
        elif spin:
            speeds = (0, -.25, -.5, .25, .5) if sweep.searching else (0, -.25, -.5)
            if (not sweep.started or not map_library.loading or data['v'] != 0 or data['w'] not in speeds):
                return 409, {'error':'Scan stopped'}
        elif moving and (map_library.loading or ((route_token is not None or voice_ack) and map_library.blocked)):
            return 409, {'error': 'Wait for map localization'}
        if route_token is not None and not routes.valid_command(route_token, data['id'], moving):
            return 409, {'error': 'The onboard route has ended'}
        if moving or route_token is not None:
            drive = sample('drive_status', .55)[1] or {}
            if (route_token and battery.trip is None and
                    (drive.get('battery') or {}).get('state') == 'reserve'):
                # The first brake from the 40 Hz worker may beat watch_drive.
                # Capture the current route before it publishes 'holding'.
                battery.watch(sys.modules[__name__], drive)
                if not routes.valid_command(route_token, data['id'], moving):
                    return 409, {'error': 'Battery reserve · route stopped'}
        if moving:
            if not battery.permit(sys.modules[__name__], drive, route_token, battery_home):
                # A command decided just before the reserve transition can
                # still be in flight. Brake it while the same runner diverts.
                if (not battery_home and route_token and routes.battery_target
                        and (drive.get('battery') or {}).get('state') == 'reserve'):
                    data = dict(data, v=0, w=0)
                    moving = False
                else:
                    if battery.trip is not None:
                        routes.stop('Battery return cancelled', block_zero=True)
                        botdrive('/stop', {})
                    return 409, {'error': 'Battery protection · motion blocked'}
        if route_token is not None:
            echo = data.pop('_wall_epoch', None)
            if moving and not route_localization.poll(sys.modules[__name__], moving=True, echo=echo):
                if not routes.valid_command(route_token, data['id'], True):
                    return 409, {'error':'Route stopped · check map position'}
                # A command computed from an earlier snapshot may race a
                # supervisor brake. Never acknowledge it as forward motion.
                code, ack = botdrive('/cmd', dict(data, v=0, w=0, arm_session=routes.arm_session))
                return code, dict(ack, wallHeld=True)
        if moving and route_token is None and not voice_ack and not spin and not following:
            if follow.session and data.get('id')==follow.session['id']:
                follow.stop('Manual control')
            voice.cancel('Manual control')
        linear = data['v']
        yaw = -2 * drive_turn_gain * data['w'] / robot_geometry['wheel_track_m']
        channel = blocking_sonar(linear, yaw)
        if channel is not None:
            # Cancel any previous command from this controller without disarming a retreat.
            code, status = botdrive('/cmd', {**data, 'v': 0, 'w': 0})
            if code != 200:
                return code, status
            if status.get('mine'):
                last_web_motion = (0.0, 0.0, 0.0)
            report_sonar(channel)
            return 409, {'error': sample('ultrasonic_stop', math.inf)[1]}
        if route_token is not None and moving:
            # Pin every route command to its original arm epoch.
            data = dict(data, arm_session=routes.arm_session)
            if battery_home:
                data['battery_home'] = True
        code, status = botdrive('/cmd', data)
        if code == 200 and status.get('mine'):
            if status.get('battery_braked'):
                last_web_motion = (0.0, 0.0, 0.0)
            elif status.get('armed'):
                last_web_motion = (time.monotonic(), linear, yaw)
            if moving:
                if route_token is None and not voice_ack and not spin and not following:
                    routes.stop('Manual control', block_zero=True)
                report_sonar(None)
        return code, status

def watch_drive():
    due = time.monotonic()
    while not stop_event.is_set():
        # Never make arm, stop, or steering wait behind a status HTTP read.
        # A concurrent command response can supersede this poll.
        code, _ = botdrive('/status')
        with drive_lock:
            status = sample('drive_status', .35)[1] if code == 200 else None
            if routes.proc is not None:
                route_localization.poll(sys.modules[__name__])
            voice.watch(status)
            if status and sonar_stops and status.get('armed'):
                stop_approach(status)
            battery.watch(sys.modules[__name__], status)
        due = next_slot(due, .04 if sweep.key else .05, time.monotonic())
        stop_event.wait(max(0., due - time.monotonic()))

def map_image(payload, *, include_raw=False):
    from map_display import GridTile
    width = payload['width']
    height = payload['height']
    resolution = payload['resolution']
    origin = payload['origin']
    if not (type(width) is int and type(height) is int and
            0 < width <= 4096 and 0 < height <= 4096 and width * height <= 12_582_912):
        raise ValueError('Invalid map size')
    if not (.01 <= resolution <= .20 and len(origin) == 3 and all(math.isfinite(v) for v in origin)):
        raise ValueError('Invalid map geometry')
    decoder = zlib.decompressobj()
    raw = decoder.decompress(b64decode(payload['cells'], validate=True), width * height + 1)
    if len(raw) != width * height or not decoder.eof:
        raise ValueError('Invalid map cells')
    if include_raw:
        return GridTile(payload, raw), raw
    return render_map(payload, raw)

def render_map(payload, raw):
    from map_display import render_map as render
    return render(payload, raw)

def working_grid(base,edits):
    from map_display import GridTile
    raw = edits.apply(base)
    if raw == base['raw_cells']:
        return base['tile'],base
    tile = GridTile(base, raw)
    packet = dict(base, tile=tile, raw_cells=raw, cells=b64encode(zlib.compress(raw,1)).decode())
    return tile,packet

def decode_grid(payload):
    tile,raw = map_image(payload,include_raw=True)
    base = dict(payload,tile=tile,raw_cells=raw)
    edits = floor_edits
    return base,edits,working_grid(base,edits)

def publish_grid(pair):
    # Both versions are exchanged together under the existing sensor lock.
    tile,grid = pair
    revision = record('map', tile)
    raw=dict(grid,id=revision)
    record('follow_grid',raw)
    windows=(follow.session or {}).get('windows')
    if windows and not map_reset['pending']:
        windows.offer(raw,(sample('map_pose',.45)[1] or {}).get('pose'),map_reset['ticket'])

def floor_trusted():
    status = map_library.position_status or {}
    alignment = status.get('alignment') or {}
    if (alignment.get('protectMap') and alignment.get('ticket')==map_reset['ticket']
            and alignment.get('instance')==map_library.instance and alignment.get('map')==map_library.active_id
            and -.02 <= time.time()-alignment['stamp'] <= 1.25):
        return False
    return (not map_library.blocked and not status.get('drift') and
            status.get('state') not in ('disagree','unavailable') and not status.get('ambiguous'))

def telemetry(compact=False, *, viewer=False, sensor_bridge=False, decision=False, follow_capture=False):
    global trajectory_until
    if viewer or compact:
        trajectory_until = time.monotonic()+4.
    if not decision:
        camera_id = inputs.camera_id()
        cpu_id, cpu = sample('cpu')
        imu_id, imu = sample('imu', 6)
    # Take one coherent set of references before interpolating or encoding.
    before_lock = time.monotonic_ns() if decision else None
    with lock:
        if before_lock is not None and profile.active:
            profile.lock_ns += time.monotonic_ns()-before_lock
        # Copy only references. All writers replace published samples. Keep
        # history and the generation fence in this same critical section.
        captured = time.monotonic()
        view = samples.copy()
        history = tuple(pose_history)
        reset = map_reset.copy()
        split_drive = decision and profile.builder is not None and profile.builder.capture(reset['pending'])
        split_sonar = decision and profile.builder is not None and profile.builder.split_sonar
    reset = {key: reset[key] for key in ('ticket', 'pending', 'error')}
    def latest(key, age=3, *, diagnostic=False):
        sample_id, stamp, value = view.get(key, (0,0,None))
        if value is not None and captured - stamp <= age:
            if decision and not diagnostic and profile.expires_us is not None and math.isfinite(age):
                profile.expires_us = min(profile.expires_us, int((stamp + age)*1e6))
            return sample_id, value
        return 0,None
    lidar_id, sweep = latest('lidar')
    _, ros = latest('ros', 8)
    map_id, _ = latest('map', math.inf)
    trajectory_id, _ = latest('trajectory', math.inf)
    _, pose = latest('map_pose', 4)
    wall = route_localization.snapshot(routes.token)
    if wall and pose:
        pose = dict(pose, wall_check=wall)
    drive_status = None if split_drive else latest('drive_status', DRIVE_MAX_AGE)[1]
    readings = [] if split_sonar else [latest(f'ultrasonic_{ch}', SONAR_MAX_AGE) for ch in channels]
    sonar = latest('ultrasonic_stop',math.inf)[1] or ''
    if reset['pending']:
        map_id = 0
        pose = None
    if ros and pose and not decision:
        topics = [*ros['topics'], '/demobot/odom']
        if map_id:
            topics.append('/map')
        ros = {**ros, 'topics': topics}
    ultrasonic = {}
    for channel, (sample_id, reading) in zip(channels, readings):
        ultrasonic[str(channel)] = {
            'id': sample_id,
            **(reading or {'state': 'unavailable', 'meters': None}),
        }
    points = sweep['points'] if sweep else []
    lidar_data = {
        'id': lidar_id,
        'stamp': sweep['stamp'] if sweep else None,
        'period': sweep['period'] if sweep else None,
        'timed': bool(sweep and sweep.get('slot_count')),
        'targetRpm': sweep.get('targetRpm') if sweep else None,
        'measuredRpm': sweep.get('measuredRpm') if sweep else None,
        'rateVerified': bool(sweep and sweep.get('rateVerified')),
        'rateRetries': sweep.get('rateRetries',0) if sweep else 0,
        'adaptive': sweep.get('adaptive',[]) if sweep else [],
        'count': len(points),
        'nearest': min((distance for _, distance, _ in points), default=None),
        # Every planner and map preview must see the same nearby returns.
        'points': points,
    }
    # One small odometry anchor per scan for planning and display. Only
    # the private ROS bridge needs the full wheel history and ray timings.
    if lidar_data['timed'] and not reset['pending']:
        window = motion_window(history, reset['ticket'], sweep['stamp']*1000, sweep['period'])
        if sensor_bridge:
            lidar_data.update(slots=sweep['slots'], slot_count=sweep['slot_count'], motion=window)
        elif pose:
            anchor = midpoint_odom(window)
            if anchor is not None:
                lidar_data.update(scan_odom=anchor, scan_ticket=reset['ticket'])
    clock_ms = round(time.time() * 1000)
    floor = None if not pose else live_floor.read(reset['ticket'], lidar_id, clock_ms)
    if decision:
        proof = {}
        # A native disk is useful only during publication of a new grid.
        # Check immutable bytes outside the sensor lock. No map decode here.
        _, published, raw = view.get('follow_grid', (0,0,None))
        status = map_library.position_status or {}
        if (map_id and raw and raw.get('id') == map_id and 0 <= captured-published <= .35
                and pose and pose.get('pose') and pose.get('wheels_online')
                and pose.get('pose_stamp_ms') and pose['pose_stamp_ms'] == pose.get('odom_stamp_ms')
                and status.get('state') == 'agree' and -.02 <= clock_ms/1000-(status.get('stamp') or 0) <= 1.25
                and lidar_data.get('scan_odom') and robot_geometry.get('footprint') and floor_trusted()):
            radius = max(math.hypot(*v) for v in robot_geometry['footprint']) + .055 + .03
            if clear_pivot(raw, pose['pose'], radius):
                proof['pivot_clearance'] = dict(id=map_id, ticket=reset['ticket'], center=pose['pose'][:2],
                    radius=radius, poseMs=pose['pose_stamp_ms'], scanId=lidar_id,
                    gridAgeMs=math.ceil((captured-published)*1000))
        return dict(clock_ms=clock_ms, lidar=lidar_data, ultrasonic=None if split_sonar else ultrasonic,
                    **({'_sonarBlock':len(channels)} if split_sonar else {}),
                    **({'_driveBlock':1} if split_drive else {}),
                    ultrasonic_stop=sonar, drive=drive_status, ros={'online':bool(ros and ros.get('online'))},
                    load=latest('route_load', diagnostic=True)[1],
                    mapping=dict(id=map_id, trajectory_id=0 if reset['pending'] else trajectory_id,
                                 reset=reset, floor=floor, **proof, **(pose or {'pose':None,'wheels_online':False})))
    # Active route and Follow workers export their actual decision inputs.
    # Do not feed a previous decision back to the worker as a new observation.
    navigation = None
    if (viewer or compact) and pose and not reset['pending']:
        frame = routes.occupancy or follow.occupancy
        if (frame and frame.get('ticket') == reset['ticket'] and
                0 < frame.get('scanId', 0) <= lidar_id and
                -20 <= clock_ms - frame.get('stampMs', 0) <= 400):
            navigation = frame
    packet = {
        **({'navigation': navigation} if navigation else {}),
        'battery': battery.report(drive_status),
        'camera': {'id': camera_id},
        'lidar': lidar_data,
        'slam_wall_restore': map_library.wall_restore,
        'ultrasonic': ultrasonic,
        'ultrasonic_stop': sonar,
        'thermal': {'cpu_id': cpu_id, 'cpu_c': cpu, 'imu_id': imu_id, 'imu_c': imu},
        'ros': ros or {'online': False, 'topics': []},
        'drive': drive_status,
        'clock_ms': clock_ms,
        'mapping': {'id': map_id, 'trajectory_id': 0 if reset['pending'] else trajectory_id,
                    'reset': reset, 'floor': floor, **(pose or {'pose': None, 'wheels_online': False})},
    }
    # The internal Follow caller needs the grid from this exact view. Keep
    # it separate from the serializable telemetry and release the lock early.
    return (packet,latest('follow_grid',math.inf)[1]) if follow_capture else packet

class Handler(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"

    def end_headers(self):
        self.send_header('Cache-Control', 'no-store')
        self.send_header('X-Content-Type-Options', 'nosniff')
        host = getattr(self, 'headers', {}).get('Host', '').partition(':')[0]
        stream_origin = f' ws://{host}:{DRIVE_STREAM_PORT}' if re.fullmatch(r'[a-zA-Z0-9.-]+', host) else ''
        self.send_header('Content-Security-Policy', "default-src 'none'; script-src 'self'; style-src 'self'; img-src 'self' blob:; "
                         f"connect-src 'self'{stream_origin}; frame-ancestors 'none'; base-uri 'none'")
        super().end_headers()

    def send(self, status, body, kind='application/json', headers=None):
        if not isinstance(body, bytes):
            body = json.dumps(body, allow_nan=False, separators=(',', ':')).encode()
        headers = dict(headers or {})
        if (kind == 'application/json' or kind.startswith('text/')) and len(body) > 1000:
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

    def stream(self, content_type, encoded=False, with_people=False):
        self.connection.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self.connection.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 24 * 1024)
        self.connection.settimeout(3)
        self.close_connection = True
        self.send_response(200)
        self.send_header('Content-Type', content_type)
        self.send_header('Transfer-Encoding', 'chunked')
        self.send_header('Connection', 'close')
        if content_type == 'application/octet-stream' and self.headers.get('X-BotBox-Video') == '2':
            self.send_header('X-BotBox-Video', '2')
        if with_people:
            self.send_header('X-BotBox-People', '1')
        if encoded:
            self.send_header('Content-Encoding', 'gzip')
            self.send_header('Vary', 'Accept-Encoding')
        self.end_headers()

    def write_chunk(self, data):
        self.wfile.write(f'{len(data):X}\r\n'.encode() + data + b'\r\n')

    def live_bytes(self):
        return json.dumps(telemetry(compact=True), allow_nan=False, separators=(',', ':')).encode()

    def stream_telemetry(self):
        encoder = zlib.compressobj(1, zlib.DEFLATED, 31) if 'gzip' in self.headers.get('Accept-Encoding', '') else None
        self.stream('text/event-stream; charset=utf-8', encoded=encoder is not None)
        due = time.monotonic()
        while not stop_event.is_set():
            data = self.live_bytes()
            event = b'data: ' + data + b'\n\n'
            if encoder is not None:
                event = encoder.compress(event) + encoder.flush(zlib.Z_SYNC_FLUSH)
            self.write_chunk(event)
            due = next_slot(due, .050, time.monotonic())
            stop_event.wait(max(0., due - time.monotonic()))

    def stream_frame(self, driving, with_people, previous):
        key, frame = camera_preview() if driving else sample('camera')
        if not frame or key == previous:
            return previous, None, None, 0
        boxes = frame_people(key, frame) if with_people else None
        with lock:
            captured = camera_times.get(key, 0)
        return key, frame if driving else parked_display(frame), boxes, captured

    def stream_camera(self, driving):
        people_requested = self.headers.get('X-BotBox-People') == '1'
        timed = self.headers.get('X-BotBox-Video') == '2'
        limited = self.headers.get('X-BotBox-Limit') == '1'
        # New clients accept results stamped with their original frame ID.
        # Legacy viewers still receive only same-exposure annotations.
        independent = timed and people_requested and getattr(self, 'async_overlay', False)
        self.stream('application/octet-stream', with_people=people_requested)
        sent_id = 0
        next_frame = next_boxes = 0.
        last_write = time.monotonic()
        # A slow viewer always gets the latest image. Never queue frames.
        if not timed:
            fps, bandwidth = (10, 360_000) if driving else (8, 800_000)
        elif driving:
            fps, bandwidth = 16, 440_000
        elif limited:
            fps, bandwidth = 17, 735_000
        else:
            fps, bandwidth = 18, 1_180_000
        while not stop_event.is_set():
            now = time.monotonic()
            if now < next_frame:
                stop_event.wait(min(.2, next_frame-now))
                continue
            detect = people_requested and (independent or not timed or now >= next_boxes)
            cpu = time.thread_time()
            frame_id, frame, boxes, stamp = self.stream_frame(driving, detect, sent_id)
            if frame and frame_id != sent_id:
                if people_requested:
                    # A zero-length field tells v2 clients to leave the previous
                    # overlay until its expiry. Never attach it to a new pose.
                    if detect and not independent:
                        next_boxes = now + .15
                        metadata = boxes or b'null'
                    else:
                        metadata = (boxes or b'') if independent else b''
                    frame = struct.pack('!H', len(metadata)) + metadata + frame
                if timed:
                    frame = struct.pack('!d', stamp) + frame
                self.write_chunk(struct.pack('!II', frame_id, len(frame)) + frame)
                sent_id = frame_id
                # Limit encoding and delivery to roughly a quarter of one core
                # per stream, excluding time waiting on the detector/network.
                work = time.thread_time() - cpu
                next_frame = now + max(1/fps, len(frame)/bandwidth, work/.24)
                last_write = time.monotonic()
            else:
                if now - last_write > 2:
                    self.write_chunk(struct.pack('!II', 0, 0))
                    last_write = now
                stop_event.wait(.015)

    def handle(self):
        try:
            super().handle()
        except (BrokenPipeError, ConnectionResetError, TimeoutError):
            pass

    def do_GET(self):
        files = {'/': ('index.html', 'text/html; charset=utf-8'), '/app.js': ('app.js', 'text/javascript; charset=utf-8'), '/map.js': ('map.js', 'text/javascript; charset=utf-8'), '/style.css': ('style.css', 'text/css; charset=utf-8')}
        files['/saved-maps.js'] = ('saved-maps.js', 'text/javascript; charset=utf-8')
        files['/sprayer.js'] = ('sprayer.js', 'text/javascript; charset=utf-8')
        files['/uwb.js'] = ('uwb.js', 'text/javascript; charset=utf-8')
        files['/uwb.css'] = ('uwb.css', 'text/css; charset=utf-8')
        files['/uwb-test.json'] = ('uwb-test.json', 'application/json')
        if self.path in files:
            name, kind = files[self.path]
            self.send(200, (ROOT / 'web' / name).read_bytes(), kind)
        elif self.path == '/api/sprayer':
            self.send(200, sprayer.status())
        elif match := re.fullmatch(r'/api/uwb(?:\?epoch=([0-9a-f]{16})&after=([0-9]{1,18}))?', self.path):
            self.send(200, uwb.snapshot(match[1] or '', int(match[2] or 0)))
        elif self.path in ('/api/follow/status','/api/follow/trace'):
            self.send(200,follow.status(trace=self.path.endswith('/trace')))
        elif match := re.fullmatch(r'/internal/sensors[?]after=([0-9]{1,20})', self.path):
            if self.client_address[0] != '127.0.0.1' or self.headers.get('Authorization') != f'Bearer {ros_token}':
                self.send(403, {'error':'ROS bridge authentication required'})
                return
            # Long poll only the most recent samples. No queue to grow while
            # the bridge is busy. The timeout keeps the ROS heartbeat alive.
            after = int(match[1])
            with sensor_update:
                sensor_update.wait_for(lambda: sensor_revision != after or stop_event.is_set(), .12)
                revision = sensor_revision
            packet = telemetry(sensor_bridge=True)
            self.send(200, {**{k:packet[k] for k in ('lidar','ultrasonic','thermal','slam_wall_restore')},
                            'steady':stable_pose(packet.get('drive'),packet.get('mapping') or {},
                                                 sample('gyro',.12)[1],time.monotonic(),time.time()*1000),
                            'revision':revision})
        elif self.path == '/api/telemetry':
            self.send(200, telemetry(viewer=self.headers.get('X-BotBox-Runner') != '1'))
        elif self.path == '/api/live':
            self.stream_telemetry()
        elif self.path in ('/api/camera-stream', '/api/camera-stream?driving=1'):
            self.stream_camera(self.path.endswith('?driving=1'))
        elif self.path == '/api/layout':
            self.send(200, robot_geometry)
        elif self.path == '/api/trajectory':
            trajectory_id, points = sample('trajectory', math.inf)
            self.send(200, {'id': trajectory_id, 'points': points or []})
        elif self.path == '/api/map':
            map_id, tile = sample('map', math.inf)
            if tile is None:
                self.send(503, {'error': 'Waiting for SLAM map'})
            else:
                self.send(200, {'id': map_id, **tile})
        elif self.path == '/api/route/grid':
            if self.client_address[0] != '127.0.0.1' or self.headers.get('X-BotBox-Grid') != '1':
                self.send(403, {'error': 'Local planner only'})
                return
            # These immutable snapshots were published together. Do all
            # encoding and network I/O outside the sensor lock.
            with lock:
                map_id, tile = sample('map', math.inf)
                _, raw = sample('follow_grid', math.inf)
                ticket = None if map_reset['pending'] else map_reset['ticket']
            try:
                packet = routes.grid_packet(map_id, tile, raw, ticket)
            except (KeyError, TypeError, ValueError, OverflowError):
                self.send(503, {'error': 'Waiting for matching occupancy data'})
                return
            self.send(200, packet, 'application/octet-stream')
        elif self.path == '/api/maps':
            status = map_library.status()
            if (status['localization'] or {}).get('drift'):
                _, crossings = sample('local_crossings', .45)
                if crossings and crossings['id'] == sample('map',math.inf)[0]:
                    status['localCrossings'] = crossings
            self.send(200, status)
        elif self.path.startswith('/api/maps/preview?id='):
            try:
                self.send(200, map_library.display_preview(self.path.split('=', 1)[1]))
            except (ValueError, OSError):
                self.send(404, {'error': 'Saved map unavailable'})
        elif self.path.partition('?')[0] in ('/api/camera.jpg', '/api/camera-preview.jpg'):
            route, _, query = self.path.partition('?')
            slow = route.endswith('preview.jpg')
            if slow:
                sample_id, frame = camera_preview()
            else:
                sample_id, frame = sample('camera')
            size = SLOW_CAMERA_SIZE if slow else CAMERA_SIZE
            headers = {'X-Frame-Id': str(sample_id), 'X-Frame-Width': str(size[0]), 'X-Frame-Height': str(size[1])}
            with lock:
                headers['X-Capture-Ms'] = str(camera_times.get(sample_id, 0))
            if frame is None:
                self.send(503, {'error': 'Waiting for camera'})
            elif query == f'after={sample_id}':
                self.send(204, b'', 'image/jpeg', headers)
            else:
                if slow:
                    with Image.open(BytesIO(frame)) as source:
                        source.thumbnail(SLOW_CAMERA_SIZE)
                        output = BytesIO()
                        source.save(output, format='JPEG', quality=52)
                        frame = output.getvalue()
                if self.headers.get('X-BotBox-People') == '1':
                    bearing = self.headers.get('X-BotBox-Bearing') == '1'
                    headers['X-Person-Boxes'] = frame_people(sample_id, frame, bearing_only=bearing).decode('ascii')
                    if bearing:
                        # Only the timestamp and normalized rectangles are consumed.
                        self.send(200, b'', 'application/octet-stream', headers)
                        return
                self.send(200, frame, 'image/jpeg', headers)
        elif self.path == '/api/odometry-input':
            _, wheels = sample('drive_status', .55)
            _, gyro = sample('gyro', .18)
            self.send(200, {'wheels': wheels, 'gyro': gyro})
        elif self.path == '/api/voice/status':
            self.send(200, voice.status())
        elif self.path == '/api/route/status':
            self.send(200, routes.status())
        elif self.path == '/api/drive/status':
            _, drive_status = sample('drive_status', .7)
            self.send(200, drive_status) if drive_status is not None else self.send(*botdrive('/status'))
        else:
            self.send(404, {'error': 'Not found'})

    def do_POST(self):
        if self.path in ('/internal/ros', '/internal/mapping', '/internal/mapping/bulk'):
            if self.client_address[0] != '127.0.0.1' or self.headers.get('Authorization') != f'Bearer {ros_token}':
                self.send(403, {'error': 'ROS bridge authentication required'})
                return
            if self.path == '/internal/ros':
                record('ros', {'online': True, 'topics': ros_channels})
                self.send(204, b'')
                return
            try:
                length = int(self.headers['Content-Length'])
                if not 0 < length <= 2_000_000:
                    raise ValueError
                data = json.loads(self.rfile.read(length))
                if self.path == '/internal/mapping/bulk':
                    self.receive_bulk(data)
                    return
                pose = data['pose']
                if pose is not None and (len(pose) != 3 or not all(math.isfinite(value) for value in pose)):
                    raise ValueError
                self.receive_mapping(data, pose)
            except (KeyError, TypeError, ValueError, binascii.Error, zlib.error):
                self.send(400, {'error': 'Invalid map or pose'})
            return

        if self.path == '/api/sprayer':
            if not self.valid_origin('X-DemoBot-Drive'):
                self.send(403, {'error': 'Use the dashboard to control the sprayer'})
                return
            try:
                size = int(self.headers.get('Content-Length', 0))
                if not 0 < size <= 512:
                    raise ValueError
                response = sprayer.request(json.loads(self.rfile.read(size)))
            except (ValueError, TypeError):
                response = 400, {'error': 'Invalid sprayer request'}
            self.send(*response)
            return
        if self.path in ('/api/follow/start','/api/follow/beat','/api/follow/stop'):
            if not self.valid_origin('X-DemoBot-Drive'):
                self.send(403, {'error':'Use the dashboard to start Follow'})
                return
            try:
                n = int(self.headers.get('Content-Length',0))
                if not 0<n<=1024:
                    raise ValueError
                data = json.loads(self.rfile.read(n))
                response = follow.request(self.path.split('/')[-1], data)
            except (KeyError, ValueError, TypeError, OverflowError):
                response = 400, {'error':'Invalid Follow request'}
            self.send(*response)
            return

        if self.path in ('/api/maps/heartbeat', '/api/maps/cancel'):
            if not self.valid_origin('X-DemoBot-Map'):
                self.send(403, {'error':'Invalid dashboard origin'})
                return
            try:
                n = int(self.headers.get('Content-Length', 0))
                if not 0 < n <= 128:
                    raise ValueError
                key = json.loads(self.rfile.read(n))['scanKey']
                if not isinstance(key,str) or not re.fullmatch('[0-9a-f]{32}',key):
                    raise ValueError
            except (TypeError,KeyError,ValueError):
                self.send(400, {'error':'Invalid key'})
                return
            if self.path.endswith('/cancel'):
                with drive_lock:
                    if sweep.key == key:
                        sweep.cancel()
                active = False
            else:
                # Only renew the live lease. Motor control and Stop still
                # serialize on drive_lock, including all confirmation retries.
                active = sweep.beat(key)
            self.send(200, {'active':active})
            return

        if self.path in ('/api/maps/save', '/api/maps/load'):
            if not self.valid_origin('X-DemoBot-Map'):
                self.send(403, {'error': 'Open the dashboard directly to manage maps'})
                return
            try:
                size = int(self.headers.get('Content-Length', 0))
                if not 0 < size <= 1024:
                    raise ValueError('Invalid map request')
                data = json.loads(self.rfile.read(size))
                if not isinstance(data, dict):
                    raise ValueError('Invalid map request')
                self.send(*map_library.begin(self.path.rsplit('/', 1)[1], data))
            except FileNotFoundError:
                self.send(404, {'error': 'Saved map unavailable'})
            except (ValueError, TypeError) as error:
                self.send(400, {'error': str(error)[:120]})
            return

        if self.path in ('/api/route/start', '/api/route/stop', '/api/voice/enable', '/api/voice/refresh', '/api/voice/disable'):
            if not self.valid_origin('X-DemoBot-Drive'):
                self.send(403, {'error': 'Open the dashboard directly to control a route'})
                return
            try:
                length = int(self.headers.get('Content-Length', 0))
                if not 0 < length <= 4096:
                    raise ValueError
                data = json.loads(self.rfile.read(length))
                if not isinstance(data, dict):
                    raise ValueError
                if self.path.startswith('/api/voice/'):
                    operation = {'enable': voice.enable, 'refresh': voice.refresh, 'disable': voice.disable}[self.path.rsplit('/', 1)[1]]
                    with drive_lock:
                        if self.path=='/api/voice/enable' and follow.session:
                            response = 409, {'error':'Stop following first'}
                        else:
                            response = operation(data)
                else:
                    with drive_lock:
                        if follow.session:
                            if self.path == '/api/route/start':
                                self.send(409, {'error':'Stop following first'})
                                return
                            follow.stop('Route stopped')
                        if self.path == '/api/route/start' and map_library.waiting_after_save:
                            self.send(409, {'error':'Waiting for a fresh position after map save'})
                            return
                        if self.path == '/api/route/start' and (map_library.blocked or map_library.wall_conflict):
                            self.send(409, {'error': 'Verify the loaded map position before starting a route'})
                            return
                        if self.path == '/api/route/start' and 'homeTicket' in data:
                            _, current = sample('map_pose', .75)
                            if (map_reset['pending'] or data['homeTicket'] != map_reset['ticket']
                                    or not current or not current.get('home') or current['home_ticket'] != map_reset['ticket']
                                    or data.get('goals') != [current['home']]):
                                self.send(409, {'error': 'Home changed · check the map again'})
                                return
                        if self.path == '/api/route/stop':
                            # Issue the immediate zero before releasing voice
                            # ownership, even on a temporary distance route.
                            response = routes.operator_stop(botdrive)
                            voice.cancel('Route controlled manually')
                        else:
                            voice.cancel('Route controlled manually')
                            response = routes.start(data, botdrive, battery_target=home_target(sys.modules[__name__]))
                self.send(*response)
            except (KeyError, TypeError, ValueError, OverflowError):
                self.send(400, {'error': 'Invalid route or voice request'})
            return

        if self.path == '/api/map/reset':
            if not self.valid_origin('X-DemoBot-Map'):
                self.send(403, {'error': 'Open the dashboard directly to reset the map'})
                return
            if self.headers.get('Content-Length') != '2' or self.rfile.read(2) != b'{}':
                self.send(400, {'error': 'Invalid reset request'})
                return
            _, mapping = sample('map_pose', 4)
            if mapping is None:
                self.send(503, {'error': 'Mapping service unavailable'})
                return
            with drive_lock:
                if map_library.saving or map_library.operation['state'] == 'working':
                    self.send(409, {'error': 'Wait for the current map operation'})
                    return
                follow.stop('Map reset')
                voice.cancel('Map reset')
                routes.stop('Route stopped · map reset')
                with lock:
                    if not map_reset['pending']:
                        invalidate_decision()
                        map_reset.update(ticket=map_reset['ticket'] + 1, pending=True, error=None, started=time.monotonic())
                    ticket = map_reset['ticket']
            self.send(202, {'ticket': ticket})
            return

        action = self.path.removeprefix('/api/drive/')
        if action not in ('arm', 'cmd', 'stop', 'speed'):
            self.send(404, {'error': 'Not found'})
            return
        if not self.valid_origin('X-DemoBot-Drive'):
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
            if action == 'arm' and 'voice' in data and type(data['voice']) is not bool:
                raise ValueError
            if action == 'cmd':
                for key in ('v', 'w'):
                    value = data[key]
                    if type(value) not in (float, int) or not math.isfinite(value) or abs(value) > 1:
                        raise ValueError
                    command[key] = value
                if abs(command['v']) + abs(command['w']) > 1.000001:
                    raise ValueError
                if command['v'] or command['w']:
                    issued = data.get('time_ms')
                    if type(issued) is not int or not -200 <= time.time() * 1000 - issued <= 475:
                        self.send(409, {'error': 'Drive command expired. Release and press again.'})
                        return
            elif action == 'speed':
                level = data['level']
                if type(level) is not int or not 0 <= level <= 2:
                    raise ValueError
                command['level'] = level
        except (KeyError, TypeError, ValueError, OverflowError):
            self.send(400, {'error': 'Invalid drive request'})
            return

        if action == 'cmd':
            token = self.headers.get('X-DemoBot-Route')
            if token is not None and self.client_address[0] != '127.0.0.1':
                self.send(403, {'error': 'Onboard route commands require a local connection'})
                return
            self.send(*forward_motion(command, token))
            return
        with drive_lock:
            if action == 'arm' and follow.session:
                self.send(409, {'error':'Stop following first'})
                return
            if action == 'speed' and sweep.key:
                self.send(409, {'error':'Stop the scan first'})
                return
            if action == 'arm':
                if map_library.saving:
                    self.send(409, {'error':'Map save in progress · wait until it finishes'})
                    return
                if map_library.loading or (data.get('voice') is True and map_library.blocked):
                    self.send(409, {'error': 'Wait for map localization'})
                    return
                code, status = botdrive('/status')
                if code != 200 or not status['online'] or status['estop'] or status['fault']:
                    self.send(409, {'error': 'Drive unavailable'})
                    return
                if data.get('voice') is True:
                    reason = voice.arm_blocker(source, status, last_web_motion)
                    if reason:
                        self.send(409, {'error': reason})
                        return
                command['dashboard'] = True
            if action == 'stop':
                sweep.cancel()
                voice.cancel('Drive stopped', forget_arm=True)
            elif action == 'speed':
                voice.cancel('Drive speed changed')
            code, result = botdrive('/' + action, command)
            if action=='stop' or (code==200 and action=='speed'):
                follow.stop('Drive stopped' if action=='stop' else 'Drive speed changed')
            if code == 200 and action == 'arm':
                voice.armed(source, pin)
            if code == 200 and action in ('stop', 'speed'):
                routes.stop('Drive stopped' if action == 'stop' else 'Route stopped · speed changed',
                            block_zero=action == 'stop')
            self.send(code, result)

    def valid_origin(self, header):
        host = self.headers.get('Host', '')
        origin = self.headers.get('Origin', '')
        local_host = f'{self.request.getsockname()[0]}:{self.server.server_port}'
        return (origin == f'http://{host}'
                and (host == local_host or origin in self.server.origins)
                and self.headers.get(header) == '1'
                and self.headers.get_content_type() == 'application/json')

    def receive_bulk(self, data):
        global bulk_revision
        revision, ticket = data['revision'], data['ticket']
        if type(revision) is not int or revision <= 0 or type(ticket) is not int:
            raise ValueError('Invalid grid revision')
        # Decode outside the sensor lock. A reset can occur during encoding.
        incoming = decode_grid(data['map']) if 'map' in data else None
        points = data.get('trajectory')
        if points is not None:
            self.check_trajectory(points)
        with lock:
            accepted = (not map_reset['pending'] and ticket == map_reset['ticket'] and revision > bulk_revision
                        and (not incoming or incoming[1] is floor_edits))
            if accepted:
                if incoming:
                    base,_,pair = incoming
                    record('source_grid',base)
                    publish_grid(pair)
                if points is not None:
                    record('trajectory', points)
                bulk_revision = revision
        self.send(200, {'accepted': accepted})

    @staticmethod
    def check_trajectory(points):
        if (not isinstance(points, list) or len(points) > 4001
                or not all(len(p) == 2 and all(math.isfinite(v) for v in p) for p in points)):
            raise ValueError('Invalid trajectory')

    def receive_mapping(self, data, pose):
        global floor_edits
        pose_writer = None
        received = round(time.time() * 1000)
        completed = data.get('reset_done')
        info = {'pose': pose, 'wheels_online': bool(data['wheels_online']), 'pose_received_ms': received}
        for key in ('pose_stamp_ms', 'map_odom_stamp_ms', 'pose_emitted_ms', 'odom_stamp_ms',
                    'wheel_stamp_ms', 'wheel_sample_id', 'slam_scan_ms','slam_result_ms',
                    'slam_latency_ms','slam_age_ms','slam_tf_seen_ms'):
            value = data.get(key)
            if value is not None and (type(value) is not int or value < 0):
                raise ValueError('Invalid pose metadata')
            info[key] = value
        for key in ('odom_pose', 'map_odom', 'raw_odom_pose'):
            vector = data.get(key)
            if vector is not None and (len(vector) != 3 or not all(math.isfinite(v) for v in vector)):
                raise ValueError('Invalid odometry')
            info[key] = vector
        bias = data.get('travel_bias')
        if type(bias) in (float, int) and math.isfinite(bias):
            info['travel_bias'] = bias
        # Support older combined bridge packets during an update.
        incoming = decode_grid(data['map']) if 'map' in data else None
        points = data.get('trajectory')
        if points is not None:
            self.check_trajectory(points)
        # A saved graph also contains earlier runs. Anchor home only after localization.
        verified = not map_library.blocked
        with lock:
            pending = map_reset['ticket'] if map_reset['pending'] else 0
            reset_succeeded = False
            if pending and completed and completed['ticket'] == pending:
                if completed['ok']:
                    reset_succeeded = True
                    floor_edits = empty_floor
                    for key in ('map', 'map_pose', 'trajectory', 'follow_grid', 'source_grid'):
                        samples.pop(key, None)
                map_reset.update(pending=False, error=None if completed['ok'] else 'SLAM reset failed')
                pending = 0
            elif pending and time.monotonic() - map_reset['started'] > 6:
                map_reset.update(pending=False, error='SLAM reset timed out')
                pending = 0
            previous = samples.get('map_pose', (0, 0, {}))[2]
            current_ticket = map_reset['ticket']
            if (not pending and data.get('ticket', current_ticket) == current_ticket and
                    (info['pose_emitted_ms'] or received) >= (previous.get('pose_emitted_ms') or 0)):
                if points is not None:
                    record('trajectory', points)
                if incoming and incoming[1] is floor_edits and not reset_succeeded:
                    base,_,pair = incoming
                    record('source_grid',base)
                    publish_grid(pair)
                home = previous.get('home') if previous.get('home_ticket') == current_ticket else None
                if home is None and verified and 'map' in samples and pose and info['wheels_online']:
                    home = pose[:2]
                info.update(home=home, home_ticket=current_ticket)
                session = (data.get('map_bridge_instance'),map_library.active_id,current_ticket)
                frame_review.update(session if verified and all(session[:2]) else None,
                                    info, map_library.position_status, received)
                gap = missed_odometry(data.get('missed_odometry'), previous.get('odom_stamp_ms'),
                                      info['odom_stamp_ms']) if previous.get('home_ticket') == current_ticket else ()
                if routes.proc is not None and not routes.cancelled and not routes.state.get('voiceMove'):
                    pose_writer = routes.decision_slot
                record('map_pose', info, odom_gap=gap, pose_writer=pose_writer)
            reply = {'reset': pending, 'ticket': current_ticket, 'has_trajectory': 'trajectory' in samples,
                     'has_map': 'map' in samples, 'trajectory_viewer': time.monotonic() < trajectory_until}
        if pose_writer is not None:
            pose_writer.publish_pose(sys.modules[__name__])
        if reset_succeeded:
            map_library.reset_done()
        reply['map_operation'] = map_library.bridge(data.get('map_operation_result'), data.get('map_bridge_instance'))
        status = map_library.position_status
        if not isinstance(status, dict):
            status = {}
        alignment = status.get('alignment') or {}
        if (verified and not pending and not reset_succeeded and info['wheels_online'] and pose
                and not status.get('drift') and not status.get('ambiguous')
                and status.get('state') in ('agree','uncertain')
                and alignment.get('ticket') == current_ticket == data.get('ticket')
                and alignment.get('instance') == data.get('map_bridge_instance') == map_library.instance
                and alignment.get('map') == map_library.active_id and alignment.get('travelDeg') is not None
                and -.02 <= time.time()-alignment['stamp'] <= 1.25):
            reply['travel_bias'] = math.radians(alignment['travelDeg'])
        self.send(200, reply)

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
    # Only the Pi supervisor shares one interpreter among sensor and control
    # threads. Limit how long Python work can defer a ready socket reader.
    sys.setswitchinterval(min(sys.getswitchinterval(),.001))
    global ros_token, ros_channels, robot_geometry, drive_turn_gain
    parser = argparse.ArgumentParser()
    parser.add_argument('--listen', action='append', default=[])
    parser.add_argument('--origin', action='append', default=[])
    parser.add_argument('--network', action='append', type=ip_network, default=[])
    parser.add_argument('--port', type=int, default=8090)
    args = parser.parse_args()
    wifi_networks = ROOT / 'wifi-networks.conf'
    if wifi_networks.is_file():
        args.network.extend(ip_network(line.strip()) for line in wifi_networks.read_text().splitlines() if line.strip())
    ros_token = (ROOT / 'ros-token').read_text().strip()
    ros_channels = list(json.loads((ROOT / 'ros-topics.json').read_text()).values())
    robot_geometry = json.loads((ROOT / 'geometry.json').read_text())
    global scan_speed_ok, voice_turn_speed_ok
    drive_config = Path.home() / 'botdrive/config.json'
    can_interface = 'can0'
    if drive_config.exists():
        config = json.loads(drive_config.read_text())
        can_interface = config.get('can_interface', 'can0')
        sprayer.pin = str(config.get('pin') or '')
        scan_speed_ok = config.get('speed_levels_rpm',[20])[0] == 20
        voice_turn_speed_ok = config.get('speed_levels_rpm', [])[:2] == [20, 40]
        drive_turn_gain = config.get('turn_gain', .6) * (-1 if config.get('swap_turn') else 1)
    from onboard import dispatcher
    routes.control_path = ADDRESS
    from decision_slot import DecisionSlot
    try:
        routes.decision_slot = DecisionSlot()
        live_floor.publication_lock = lock
        live_floor.invalidate = lambda: invalidate_decision('floor')
        threading.Thread(target=routes.decision_slot.run, args=(sys.modules[__name__],),
                         daemon=True, name='route-snapshot').start()
    except (OSError, AttributeError, ValueError):
        routes.decision_slot = None
        print('Waypoint sensor slot unavailable, using the local socket', flush=True)
    config = dict(port=args.port,listen=args.listen or ['127.0.0.1'],origins=args.origin,
                  networks=[str(n) for n in args.network])
    # Start the control socket before ROS and the presentation process.
    # No route, motor, sensor or planner thread waits on a browser connection.
    with Service(dispatcher(sys.modules[__name__],args)) as service, ThreadPoolExecutor(max_workers=12) as pool:
        pool.submit(service.serve_forever)
        gateway = subprocess.Popen([sys.executable,'-B','-u',str(ROOT/'web_gateway.py'),json.dumps(config)])
        pool.submit(revise_floor, sys.modules[__name__])
        pool.submit(live_floor.run, ROOT, floor_snapshot, stop_event)
        pool.submit(inputs.run, stop_event, sample)
        for collector in (lidar, measure_ranges, measure_temperatures, measure_imu):
            pool.submit(repeat, collector)
        pool.submit(watch_hardware)
        pool.submit(watch_drive)
        threading.Thread(target=sprayer.run, args=(stop_event, can_interface),
                         name='sprayer-can', daemon=True).start()
        start_localization()
        pool.submit(asyncio.run, run_drive_stream(tuple(args.network), frozenset(args.origin), args.port, stop_event, forward_motion))
        signal.signal(signal.SIGTERM, lambda *_: stop_event.set())
        signal.signal(signal.SIGINT, lambda *_: stop_event.set())
        while not stop_event.wait(.2):
            if gateway.poll() is not None:
                # Loss of operator access must never leave an autonomous
                # session alive through a gateway restart.
                with drive_lock:
                    if routes.proc or follow.session or sweep.key or voice.status()['enabled'] or any(last_web_motion[1:]):
                        botdrive('/stop',{})
                print('Operator gateway exited. Stopping controller.',flush=True)
                stop_event.set()
        follow.stop('Dashboard shutting down')
        people.close()
        sweep.cancel()
        voice.cancel('Dashboard shutting down', forget_arm=True)
        routes.stop('Dashboard shutting down')
        if gateway.poll() is None:
            gateway.terminate()
        try:
            gateway.wait(timeout=2)
        except subprocess.TimeoutExpired:
            gateway.kill()
            gateway.wait()
        service.shutdown()
        with lock:
            running = list(commands)
        for proc in running:
            if proc.poll() is None:
                proc.send_signal(signal.SIGINT)

if __name__ == '__main__':
    main()
