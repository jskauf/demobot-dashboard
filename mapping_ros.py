"""Wheel odometry, SLAM map delivery, and DemoBot's sensor transforms."""

from base64 import b64encode
from concurrent.futures import ProcessPoolExecutor, ThreadPoolExecutor
import multiprocessing
import json
import math
import os
import re
import struct
from pathlib import Path
import time
import threading
from urllib.request import Request
from control_bus import open_bridge as urlopen
from control_timing import MotionReader, POSE_PERIOD
from travel_model import TravelModel
import zlib
import uuid

from geometry_msgs.msg import TransformStamped, PoseWithCovarianceStamped
from map_demand import MapDemand, frontier_ahead
from correction_clock import CorrectionClock
from nav_msgs.msg import OccupancyGrid, Odometry
import rclpy
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from rclpy.serialization import deserialize_message
from slam_toolbox.srv import DeserializePoseGraph, Reset, SerializePoseGraph
from visualization_msgs.msg import Marker, MarkerArray
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, StaticTransformBroadcaster, TransformBroadcaster, TransformException

ROOT = Path(__file__).resolve().parent
GEOMETRY = json.loads((ROOT / 'geometry.json').read_text())
TOKEN = (ROOT / 'ros-token').read_text().strip()
DASHBOARD = 'http://127.0.0.1:8090'

def stamp_ms(stamp):
    return stamp.sec * 1000 + stamp.nanosec // 1_000_000

def fetch_motion():
    with urlopen(DASHBOARD + '/api/odometry-input', timeout=.09) as response:
        return json.load(response)

def post_mapping(path, data, timeout):
    request = Request(DASHBOARD + path, data=json.dumps(data, separators=(',', ':')).encode(),
                      headers={'Content-Type': 'application/json', 'Authorization': f'Bearer {TOKEN}'})
    with urlopen(request, timeout=timeout) as response:
        return json.load(response)

def set_yaw(rotation, yaw):
    rotation.z = math.sin(yaw / 2)
    rotation.w = math.cos(yaw / 2)

def get_yaw(rotation):
    return math.atan2(
        2 * (rotation.w * rotation.z + rotation.x * rotation.y),
        1 - 2 * (rotation.y * rotation.y + rotation.z * rotation.z),
    )

def _trail_headers(raw, markers):
    """Locate only the changing Header.stamp fields in a ROS-decoded graph.

    The Jazzy publisher restamps its markers on every publication. Learn
    their offsets from a successfully deserialized little-endian CDR array.
    Never guess fields for an unknown encoding or an unrecognized layout.
    """
    if (not isinstance(raw, bytes) or raw[:2] != b'\x00\x01' or
            raw[4:8] != struct.pack('<I', len(markers))):
        return None

    def field(value):
        value = value.encode() + b'\0'
        return struct.pack('<I', len(value)) + value

    fields = {}
    offsets = []
    cursor = 8
    for m in markers:
        key = (m.header.frame_id, m.ns)
        if key not in fields:
            fields[key] = field(key[0]), field(key[1])
        frame, ns = fields[key]
        stamp = m.header.stamp
        prefix = struct.pack('<iI', stamp.sec, stamp.nanosec) + frame
        start = raw.find(prefix, cursor)
        if start < 0 or start % 4 or (not offsets and start != 8):
            return None
        # CDR string padding is not required to be zero.
        ns_at = (start + len(prefix) + 3) & ~3
        id_at = (ns_at + len(ns) + 3) & ~3
        if not raw.startswith(ns, ns_at) or not raw.startswith(struct.pack('<iii', m.id, m.type, m.action), id_at):
            return None
        offsets.append(start)
        cursor = id_at + 12
    return offsets


def _same_trail(raw, previous, offsets):
    # Compare every byte other than the known stamps. A correction to an
    # interior vertex matters even when count, endpoints and tile match.
    if raw == previous:
        return True
    if len(raw) != len(previous):
        return False
    cursor = 0
    for start in offsets:
        if raw[cursor:start] != previous[cursor:start]:
            return False
        cursor = start + 8
    return raw[cursor:] == previous[cursor:]


# Private to the single display subprocess. Keep one graph, never a history.
_trail_cache = None


def decode_trajectory(raw, loaded_after_ms):
    """Decode the trail for display only, keeping all ROS node state in the parent."""
    global _trail_cache
    if _trail_cache is not None:
        previous, offsets, points = _trail_cache
        if _same_trail(raw, previous, offsets):
            # A graph reset may reload identical geometry. Always check the
            # NEW marker timestamps against the current load boundary.
            if loaded_after_ms and not any(sec * 1000 + ns // 1_000_000 > loaded_after_ms
                                           for sec, ns in (struct.unpack_from('<iI', raw, i) for i in offsets)):
                return None
            return points
    message = deserialize_message(raw, MarkerArray)
    if loaded_after_ms and not any(stamp_ms(m.header.stamp) > loaded_after_ms for m in message.markers):
        return None
    vertices = sorted((m for m in message.markers if m.ns == 'slam_toolbox' and m.action == Marker.ADD),
                      key=lambda m: m.id)
    if not vertices:
        return None
    visible = vertices[::max(1, math.ceil(len(vertices) / 4000))]
    if visible[-1].id != vertices[-1].id:
        visible.append(vertices[-1])
    points = [[round(m.pose.position.x, 3), round(m.pose.position.y, 3)] for m in visible]
    offsets = _trail_headers(raw, message.markers)
    _trail_cache = (raw, offsets, points) if offsets else None
    return points


def _trail_priority():
    from compute_pool import limit_background
    limit_background()
    # The preview worker can fall behind without delaying pose or odometry.
    try:
        os.nice(5)
    except (AttributeError, OSError):
        pass


class TrailDecoder:
    """One in-flight decode and the latest waiting graph. Never wait on the pose timer."""
    def __init__(self):
        self.worker = ProcessPoolExecutor(max_workers=1, mp_context=multiprocessing.get_context('spawn'),
                                          initializer=_trail_priority)
        self.future = self.pending = None
        self.next_preview = 0.
        self.discard = False
        self.viewer = True
        self.preview_ready = False

    def push(self, raw, loaded_after_ms):
        self.pending = (raw, loaded_after_ms)

    def poll(self):
        result = None
        if self.future is not None:
            if not self.future.done():
                return None
            done, self.future = self.future, None
            if not self.discard:
                result = done.result()
                if result:
                    self.preview_ready = True
        # Seed the initial historical path once, including after graph load.
        # With no viewer, retain just the newest raw update for reconnection.
        if not getattr(self, 'viewer', True) and self.preview_ready:
            return result
        if self.pending is not None and time.monotonic() >= self.next_preview:
            self.next_preview = time.monotonic() + 1.
            args, self.pending = self.pending, None
            self.discard = False
            self.future = self.worker.submit(decode_trajectory, *args)
        return result

    def clear(self):
        # A graph already being decoded can finish after a map load or reset.
        self.discard = True
        self.next_preview = 0.
        self.pending = None
        self.preview_ready = False

    def close(self):
        self.worker.shutdown(wait=True, cancel_futures=True)


class MappingTransformReceiver:
    """Consume current TF independently of the odometry and occupancy-grid callbacks."""
    def __init__(self, buffer, context):
        self.node = Node('demobot_mapping_tf_receiver', context=context, use_global_arguments=False,
                         enable_rosout=False, start_parameter_services=False)
        # Keep enough packets for interleaved map and odometry writers. A missing
        # dynamic packet is superseded by the next update from the same writer.
        dynamic = QoSProfile(depth=8, reliability=ReliabilityPolicy.BEST_EFFORT,
                             durability=DurabilityPolicy.VOLATILE)
        static = QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE,
                            durability=DurabilityPolicy.TRANSIENT_LOCAL)

        def receive(message):
            for transform in message.transforms:
                # This node owns odom -> base_link and inserts it at publication.
                # Skip the later /tf echo, including any queued older samples.
                if transform.header.frame_id == 'odom' and transform.child_frame_id == 'base_link':
                    continue
                buffer.set_transform(transform, 'demobot_mapping_tf_receiver')

        def receive_static(message):
            for transform in message.transforms:
                buffer.set_transform_static(transform, 'demobot_mapping_tf_receiver')

        self.node.create_subscription(TFMessage, '/tf', receive, dynamic)
        self.node.create_subscription(TFMessage, '/tf_static', receive_static, static)
        self.executor = SingleThreadedExecutor(context=context)
        self.executor.add_node(self.node)
        self.thread = threading.Thread(target=self.spin, name='mapping-tf')
        self.thread.start()

    def spin(self):
        try:
            self.executor.spin()
        except ExternalShutdownException:
            pass

    def close(self):
        self.executor.shutdown()
        self.thread.join()
        self.executor.remove_node(self.node)
        self.node.destroy_node()

class DemoBotMapping(Node):
    def __init__(self):
        super().__init__('demobot_mapping')
        self.tf = TransformBroadcaster(self)
        self.static_tf = StaticTransformBroadcaster(self)
        self.buffer = Buffer()
        self.odom = self.create_publisher(Odometry, '/demobot/odom', 10)
        self.map_demand = MapDemand()
        self.correction_clock = CorrectionClock()
        self.grid_subscription = self.subscribe_grid(initial=True)
        self.grid_wheels, self.grid_bridge_ok = None, -math.inf
        self.create_subscription(PoseWithCovarianceStamped, '/pose', self.graph_changed,
                                 QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.create_timer(.1, self.check_map_demand)
        self.io = ThreadPoolExecutor(max_workers=2, thread_name_prefix='mapping-http')
        self.bulk_future = self.pose_future = None
        self.missed_odometry = []
        self.server_ticket = None
        self.last_pose_warning = self.last_bulk_warning = -10.
        self.wheel_stamp_ms = self.wheel_sample_id = self.odom_stamp_ms = None
        self.odom_wheels = (None, None)
        self.wheel_generation = None
        self.latest_map = self.pending_map = None
        self.map_signature = None
        self.grid_epoch = 0
        self.grid_window = time.monotonic()
        self.grids_received = self.grids_delivered = self.grid_peak_ms = 0
        self.trajectory = None
        self.trajectory_pending = False
        # Normal rclpy subscriptions materialize thousands of markers before
        # the callback runs, starving the odometry and position timers.
        self.trail_decoder = TrailDecoder()
        self.create_subscription(MarkerArray, '/slam_toolbox/graph_visualization',
                                 self.receive_trajectory, 1, raw=True)
        self.reset_client = self.create_client(Reset, '/slam_toolbox/reset')
        self.bridge_instance = uuid.uuid4().hex
        self.graph_save = self.create_client(SerializePoseGraph, '/slam_toolbox/serialize_map')
        self.graph_load = self.create_client(DeserializePoseGraph, '/slam_toolbox/deserialize_map')
        self.graph_future = self.graph_op = self.graph_result = None
        self.loaded_after_ms = 0
        self.reset_future = None
        self.reset_ticket = 0
        self.reset_done = None
        self.x = self.y = self.heading = 0.0
        self.travel = TravelModel()
        self.linear_speed = self.turn_speed = 0.0
        self.clock_time = time.monotonic()
        self.last_speed = -math.inf
        self.gyro = None
        self.gyro_epoch = None
        self.gyro_offset = 0.0
        self.listener = MappingTransformReceiver(self.buffer, self.context)
        self.publish_sensor_frames()
        self.create_timer(POSE_PERIOD, self.update_pose)
        # Start the read a quarter period ahead. Never wait for it in ROS.
        self.motion_reader = MotionReader(fetch_motion, time.monotonic() + .75 * POSE_PERIOD)

    def publish_sensor_frames(self):
        def static_frame(name, geometry):
            transform = TransformStamped()
            transform.header.stamp = self.get_clock().now().to_msg()
            transform.header.frame_id = 'base_link'
            transform.child_frame_id = name
            transform.transform.translation.x = geometry['x']
            transform.transform.translation.y = geometry['y']
            transform.transform.translation.z = geometry.get('z', .13)
            set_yaw(transform.transform.rotation, math.radians(geometry['yaw_deg']))
            return transform

        transforms = [static_frame('lidar_frame', GEOMETRY['lidar'])]
        for sensor in GEOMETRY['ultrasonic']:
            transforms.append(static_frame('ultrasonic_' + str(sensor['channel']) + '_frame', sensor))
        self.static_tf.sendTransform(transforms)

    def update_pose(self):
        motion = self.motion_reader.take()
        if motion is not None:
            self.apply_motion(motion)
        self.update_odometry()
        self.update_dashboard()

    def apply_motion(self, motion):
        self.grid_wheels = motion.get('wheels') if isinstance(motion,dict) else None
        try:
            gyro = motion['gyro']
            if gyro is None or (isinstance(gyro, dict) and 'epoch' in gyro and
                                all(type(gyro.get(k)) in (int, float) and math.isfinite(gyro[k])
                                    for k in ('stamp', 'rate', 'yaw'))):
                self.gyro = gyro
            wheels = motion['wheels']
            if not wheels or not wheels['online'] or len(wheels['rpm']) != 2:
                raise ValueError('Wheels unavailable')
            generation = wheels.get('drive_generation')
            sample = wheels['rpm_sample_id']
            stamp = wheels['rpm_stamp_ms']
            if generation == self.wheel_generation and self.wheel_sample_id is not None and sample <= self.wheel_sample_id:
                # Do not reset freshness from a duplicate dashboard poll.
                return
            now = time.monotonic()
            acquired = wheels.get('rpm_mono_ms')
            age = now - acquired/1000 if acquired is not None else time.time() - stamp/1000
            if not -.001 <= age <= .7:
                raise ValueError('Expired wheel sample')
            speed_per_rpm = math.tau * GEOMETRY['wheel_radius_m'] / 60
            rpm = wheels.get('odom_rpm', wheels['rpm'])
            if len(rpm) != 2 or not all(type(x) in (int, float) and math.isfinite(x) for x in rpm):
                raise ValueError('Invalid wheel pair')
            left, right = [x * speed_per_rpm for x in rpm]
            self.linear_speed = (left + right) / 2
            self.turn_speed = (right - left) / GEOMETRY['wheel_track_m']
            self.wheel_stamp_ms, self.wheel_sample_id = stamp, sample
            self.wheel_generation = generation
            self.last_speed = now - age
        except (ValueError, KeyError, TypeError):
            self.last_speed = -math.inf
            self.wheel_sample_id = self.wheel_stamp_ms = None

    def update_odometry(self):
        now = time.monotonic()
        dt = min(now - self.clock_time, .18)
        self.clock_time = now
        if now - self.last_speed > .7:
            self.linear_speed = self.turn_speed = 0.0
            self.odom_wheels = (None, None)
        else:
            self.odom_wheels = (self.wheel_stamp_ms, self.wheel_sample_id)
        turn_speed = self.turn_speed
        heading_change = turn_speed * dt
        gyro = self.gyro
        if gyro and 0 <= now - gyro['stamp'] < .18:
            turn_speed = gyro['rate']
            measured = gyro['yaw'] + turn_speed * (now - gyro['stamp'])
            if self.gyro_epoch != gyro['epoch']:
                self.gyro_offset = self.heading - measured
                self.gyro_epoch = gyro['epoch']
            heading_change = math.remainder(measured + self.gyro_offset - self.heading, math.tau)
        else:
            self.gyro_epoch = None
        mid_heading = self.heading + heading_change / 2
        bias = self.travel.step(mid_heading, self.linear_speed, turn_speed, dt, now,
                                now-self.last_speed <= .18 and self.gyro_epoch is not None)
        self.x += self.linear_speed * math.cos(mid_heading-bias) * dt
        self.y += self.linear_speed * math.sin(mid_heading-bias) * dt
        self.heading = (self.heading + heading_change + math.pi) % math.tau - math.pi

        stamp = self.get_clock().now().to_msg()
        self.odom_stamp_ms = stamp_ms(stamp)
        transform = TransformStamped()
        transform.header.stamp, transform.header.frame_id = stamp, 'odom'
        transform.child_frame_id = 'base_link'
        transform.transform.translation.x = self.x
        transform.transform.translation.y = self.y
        set_yaw(transform.transform.rotation, self.heading)
        # Do not wait for our own /tf subscription to catch up after a grid
        # callback. Feed the identical stamped sample to the local TF chain.
        # lookup_transform still requires a matching SLAM map -> odom sample.
        self.buffer.set_transform(transform, 'demobot_mapping')
        self.tf.sendTransform(transform)

        message = Odometry()
        message.header = transform.header
        message.child_frame_id = transform.child_frame_id
        message.pose.pose.position.x = self.x
        message.pose.pose.position.y = self.y
        message.pose.pose.orientation = transform.transform.rotation
        message.twist.twist.linear.x = self.linear_speed * math.cos(bias)
        message.twist.twist.linear.y = -self.linear_speed * math.sin(bias)
        message.twist.twist.angular.z = turn_speed
        self.odom.publish(message)

    def subscribe_grid(self, *, initial=False):
        # A transient subscriber on wake could mistake an old latched grid
        # for a new one. Wait for the next publication on the live connection.
        durability = DurabilityPolicy.TRANSIENT_LOCAL if initial else DurabilityPolicy.VOLATILE
        return self.create_subscription(OccupancyGrid, '/map', self.receive_map,
                                        QoSProfile(depth=1, durability=durability))

    def graph_changed(self, message):
        # SLAM publishes a pose for accepted scans, independently of /map.
        self.map_demand.refresh = True
        if message.header.frame_id != 'map' or self.reset_future is not None:
            return
        stamp = message.header.stamp
        # Never block odometry to wait for TF. Missing history is unknown.
        try:
            tf = self.buffer.lookup_transform('odom', 'base_link', Time.from_msg(stamp)).transform
        except TransformException:
            return
        p = message.pose.pose
        self.correction_clock.observe(stamp_ms(stamp), round(time.time()*1000),
            [p.position.x,p.position.y,get_yaw(p.orientation)],
            [tf.translation.x,tf.translation.y,get_yaw(tf.rotation)])

    def check_map_demand(self):
        now = time.monotonic()
        healthy = (self.server_ticket is not None and self.map_signature is not None
                   and self.graph_op is None and self.reset_future is None and not self.reset_done
                   and now - self.grid_bridge_ok <= .35)

        def frontier(direction):
            # A zero-timeout lookup only when the bounded probe is due.
            # Keep the ROS array in place regardless of the floor's size.
            grid = self.latest_map
            if grid is None:
                return True
            info = grid.info
            origin = info.origin
            try:
                tf = self.buffer.lookup_transform('map', 'base_link', Time()).transform
                return frontier_ahead(
                    (info.resolution, get_yaw(origin.orientation), origin.position.x, origin.position.y,
                     info.width, info.height, grid.data),
                    (tf.translation.x, tf.translation.y, get_yaw(tf.rotation)), direction)
            except (TransformException, ArithmeticError, ValueError, IndexError):
                return True

        want = self.map_demand.needed(now, (self.server_ticket,self.grid_epoch),
                                      self.grid_wheels, self.gyro, healthy, frontier=frontier)
        if want and self.grid_subscription is None:
            self.grid_subscription = self.subscribe_grid()
        elif (not want and self.grid_subscription is not None
              and self.pending_map is None and self.bulk_future is None):
            if self.destroy_subscription(self.grid_subscription):
                self.grid_subscription = None

    def receive_map(self, grid):
        if self.graph_op and self.graph_op['action'] == 'load':
            return
        if self.loaded_after_ms and stamp_ms(grid.header.stamp) <= self.loaded_after_ms:
            return
        # The odometry timer shares this executor. Hand off the ROS message
        # without copying or checksumming its multi-megabyte array here.
        self.latest_map = self.pending_map = grid
        self.grids_received += 1
        self.deliver_bulk()

    def map_payload(self, grid):
        origin = grid.info.origin
        return {
            'width': grid.info.width,
            'height': grid.info.height,
            # ROS stores resolution as float32, which puts 1 cm just below 0.01.
            'resolution': round(grid.info.resolution, 8),
            'origin': [origin.position.x, origin.position.y, get_yaw(origin.orientation)],
            'cells': b64encode(zlib.compress(grid.data, level=2)).decode(),
        }

    def receive_trajectory(self, raw):
        if self.graph_op and self.graph_op['action'] == 'load':
            return
        self.trail_decoder.push(raw, self.loaded_after_ms)

    def collect_trajectory(self):
        try:
            points = self.trail_decoder.poll()
        except Exception as error:
            if time.monotonic() - self.last_bulk_warning > 5:
                self.get_logger().warning(f'Trajectory preview unavailable: {error}')
                self.last_bulk_warning = time.monotonic()
            return
        if points and points != self.trajectory:
            self.trajectory = points
            self.trajectory_pending = True

    def upload_bulk(self, grid, trajectory, ticket, revision, accepted_signature):
        data = {'ticket': ticket, 'revision': revision}
        signature = None
        if grid is not None:
            origin = grid.info.origin
            signature = (grid.info.width, grid.info.height, grid.info.resolution,
                         origin.position.x, origin.position.y, get_yaw(origin.orientation),
                         zlib.crc32(grid.data))
            if signature != accepted_signature:
                data['map'] = self.map_payload(grid)
            elif trajectory is None:
                return True, signature, 0
        if trajectory is not None:
            data['trajectory'] = trajectory
        reply = post_mapping('/internal/mapping/bulk', data, 1.5)
        elapsed_ms = (time.monotonic_ns() - revision) // 1_000_000
        return reply['accepted'], signature, max(1, elapsed_ms) if 'map' in data else 0

    def deliver_bulk(self):
        if self.bulk_future is not None:
            if not self.bulk_future.done():
                return
            try:
                accepted, signature, elapsed_ms = self.bulk_future.result()
                grid, trajectory, ticket, epoch = self.bulk_sent
                if accepted and ticket == self.server_ticket and epoch == self.grid_epoch:
                    if signature is not None:
                        self.map_signature = signature
                        if hasattr(self, 'map_demand'):
                            self.map_demand.accepted((ticket,epoch), signature)
                    if elapsed_ms:
                        self.grids_delivered += 1
                        self.grid_peak_ms = max(self.grid_peak_ms, elapsed_ms)
                    if grid is self.pending_map:
                        self.pending_map = None
                    if trajectory is self.trajectory:
                        self.trajectory_pending = False
            except (OSError, ValueError, KeyError) as error:
                if time.monotonic() - self.last_bulk_warning > 5:
                    self.get_logger().warning(f'Map or trajectory upload failed: {error}')
                    self.last_bulk_warning = time.monotonic()
            self.bulk_future = self.bulk_sent = None
        now = time.monotonic()
        if now - self.grid_window >= 30:
            self.get_logger().info(f'Grid delivery over {now-self.grid_window:.1f}s '
                                   f'received={self.grids_received} changed={self.grids_delivered} '
                                   f'max_upload_ms={self.grid_peak_ms}')
            self.grid_window = now
            self.grids_received = self.grids_delivered = self.grid_peak_ms = 0
        if self.server_ticket is None or self.reset_future is not None or self.reset_done is not None:
            return
        trajectory = self.trajectory if self.trajectory_pending else None
        if self.pending_map is not None or trajectory is not None:
            self.bulk_sent = (self.pending_map, trajectory, self.server_ticket, self.grid_epoch)
            self.bulk_future = self.io.submit(self.upload_bulk, self.pending_map, trajectory,
                                              self.server_ticket, time.monotonic_ns(), self.map_signature)

    def invalidate_graph_cache(self):
        self.trail_decoder.clear()
        self.correction_clock = CorrectionClock()
        self.correction_clock.reset(round(time.time()*1000))
        self.grid_epoch += 1
        self.latest_map = self.pending_map = self.map_signature = None
        self.trajectory = None
        self.trajectory_pending = False

    def request_graph_operation(self, op):
        if self.graph_future is not None:
            return
        if not op:
            self.graph_result = None
            return
        op_id = op.get('id')
        if self.graph_result and self.graph_result['id'] == op_id:
            return
        if not isinstance(op_id, str) or not op_id or len(op_id) > 100:
            return
        action = op.get('action')
        try:
            stem = op.get('base', '')
            if not isinstance(stem, str) or not re.fullmatch(r'/maps/library/[0-9a-f]{32}/graph', stem):
                raise ValueError('Invalid graph library path')
            path = Path(stem)
            if path.resolve() != path or not path.parent.is_dir():
                raise ValueError('Saved map directory is unavailable in ROS')
            if action == 'save':
                client = self.graph_save
                request = SerializePoseGraph.Request()
                if any(path.with_suffix(ext).exists() for ext in ('.posegraph', '.data')):
                    raise ValueError('Refusing to overwrite an existing saved graph')
            elif action == 'load':
                client = self.graph_load
                if any(not path.with_suffix(ext).is_file() or path.with_suffix(ext).is_symlink()
                       or not path.with_suffix(ext).stat().st_size for ext in ('.posegraph', '.data')):
                    raise ValueError('Saved graph is incomplete')
                pose = op.get('pose')
                if (not isinstance(pose, list) or len(pose) != 3
                        or not all(type(v) in (int,float) and math.isfinite(v) for v in pose)):
                    raise ValueError('Loading requires a scan-matched map pose')
                request = DeserializePoseGraph.Request()
                request.match_type = request.START_AT_GIVEN_POSE
                request.initial_pose.x, request.initial_pose.y, request.initial_pose.theta = map(float, pose)
            else:
                raise ValueError('Unknown map operation')
            if not client.service_is_ready():
                return
            request.filename = stem
            self.graph_future = client.call_async(request)
            self.graph_op = {'id': op_id, 'action': action, 'base': stem}
            self.graph_result = None
            if action == 'load':
                self.invalidate_graph_cache()
        except (OSError, TypeError, ValueError) as error:
            self.graph_result = {'id': op_id, 'ok': False, 'reason': str(error),
                                 'completed_ms': round(time.time()*1000)}

    def finish_graph_operation(self):
        if self.graph_future is None or not self.graph_future.done():
            return
        op = self.graph_op
        try:
            result = self.graph_future.result()
            if result is None:
                raise ValueError('No response from SLAM')
            if op['action'] == 'save':
                base = Path(op['base'])
                if result.result != SerializePoseGraph.Response.RESULT_SUCCESS or not all(
                    base.with_suffix(ext).is_file() and base.with_suffix(ext).stat().st_size
                    for ext in ('.data','.posegraph')):
                    raise ValueError('SLAM could not write both graph files')
            ok, reason = True, 'Saved graph' if op['action'] == 'save' else 'Loaded graph; verifying live scans'
        except Exception as error:
            ok, reason = False, str(error)[:200]
        completed = round(time.time()*1000)
        if op['action'] == 'load':
            self.loaded_after_ms = completed
            self.invalidate_graph_cache()
        self.graph_result = {'id': op['id'], 'ok': ok, 'reason': reason, 'completed_ms': completed}
        self.graph_op = self.graph_future = None

    def update_dashboard(self):
        self.finish_graph_operation()
        self.collect_trajectory()
        if self.reset_future is not None and self.reset_future.done():
            try:
                ok = self.reset_future.result().result == Reset.Response.RESULT_SUCCESS
            except Exception as error:
                self.get_logger().warning(f'SLAM reset failed: {error}')
                ok = False
            self.reset_done = {'ticket': self.reset_ticket, 'ok': ok}
            self.reset_future = None
            if ok:
                self.invalidate_graph_cache()
        if self.pose_future is not None:
            if not self.pose_future.done():
                # Retain actual odometry while the last HTTP/IPC response is
                # pending. Only the newest pose will count as a live update.
                self.missed_odometry.append([self.odom_stamp_ms, time.monotonic()-self.last_speed <= .7,
                                             self.x,self.y,self.heading])
                del self.missed_odometry[:-5]
                self.deliver_bulk()
                return
            try:
                reply = self.pose_future.result()
                reset = reply['reset']
                self.grid_bridge_ok = (time.monotonic() if reply.get('has_map')
                                       and not reset and not reply.get('map_operation') else -math.inf)
                self.travel.receive(reply.get('travel_bias'), time.monotonic(),
                                    reset=bool(reset or self.server_ticket != reply['ticket']))
                self.trail_decoder.viewer = reply.get('trajectory_viewer', True) is not False
                if not reset and self.reset_future is None:
                    self.request_graph_operation(reply.get('map_operation'))
                if self.server_ticket != reply['ticket']:
                    self.map_signature = None
                    self.missed_odometry.clear()
                self.server_ticket = reply['ticket']
                if self.reset_done and not reset:
                    self.reset_done = None
                if self.trajectory is not None and not reply.get('has_trajectory', True):
                    self.trajectory_pending = True
                if not reply.get('has_map', True) and self.pending_map is None and self.bulk_future is None:
                    self.map_signature = None
                    self.pending_map = self.latest_map
                if not reset and self.reset_future is None:
                    self.reset_ticket = self.server_ticket
                if reset and reset != self.reset_ticket and self.graph_future is None and self.reset_client.service_is_ready():
                    self.reset_ticket = reset
                    self.reset_done = None
                    self.reset_future = self.reset_client.call_async(Reset.Request(pause_new_measurements=False))
            except (OSError, ValueError, KeyError) as error:
                if time.monotonic() - self.last_pose_warning > 5:
                    self.get_logger().warning(f'Pose upload failed: {error}')
                    self.last_pose_warning = time.monotonic()
        pose = pose_stamp = correction_stamp = map_odom = None
        try:
            stamped = self.buffer.lookup_transform('map', 'base_link', Time())
            transform = stamped.transform
            pose = [transform.translation.x, transform.translation.y, get_yaw(transform.rotation)]
            pose_stamp = stamp_ms(stamped.header.stamp)
            # Retain the actual latest SLAM transform for route replay. Its
            # publication stamp can differ from the interpolated base pose.
            tf = self.buffer.lookup_transform('map', 'odom', Time())
            correction_stamp = stamp_ms(tf.header.stamp)
            shift = tf.transform.translation
            map_odom = [shift.x, shift.y, get_yaw(tf.transform.rotation)]
        except TransformException:
            pass
        if (self.graph_op and self.graph_op['action'] == 'load') or (
                self.loaded_after_ms and (not pose_stamp or pose_stamp <= self.loaded_after_ms
                                          or not correction_stamp or correction_stamp <= self.loaded_after_ms)):
            pose = pose_stamp = correction_stamp = map_odom = None
        data = {'map_bridge_instance': self.bridge_instance, 'map_operation_result': self.graph_result, 'pose': pose, 'pose_stamp_ms': pose_stamp, 'map_odom_stamp_ms': correction_stamp,
                'map_odom': map_odom, 'pose_emitted_ms': round(time.time() * 1000), 'odom_stamp_ms': self.odom_stamp_ms,
                'odom_pose': [self.x, self.y, self.heading], 'wheel_stamp_ms': self.odom_wheels[0],
                'wheel_sample_id': self.odom_wheels[1], 'wheels_online': time.monotonic() - self.last_speed <= .7,
                'reset_done': self.reset_done, 'ticket': self.server_ticket}
        data.update(raw_odom_pose=[self.travel.raw_x,self.travel.raw_y,self.heading],
                    travel_bias=self.travel.used)
        data.update(self.correction_clock.sample(map_odom, data['pose_emitted_ms']))
        if self.missed_odometry:
            data['missed_odometry'], self.missed_odometry = self.missed_odometry, []
        self.pose_future = self.io.submit(post_mapping, '/internal/mapping', data, .35)
        self.deliver_bulk()

def main():
    rclpy.init()
    node = DemoBotMapping()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.motion_reader.close()
        node.listener.close()
        node.trail_decoder.close()
        node.io.shutdown(wait=True, cancel_futures=True)
        node.destroy_node()
        rclpy.try_shutdown()

if __name__ == '__main__':
    main()
