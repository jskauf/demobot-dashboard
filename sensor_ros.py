"""Publish the robot's sensor samples to ROS 2 with sensor-data QoS."""

from copy import deepcopy
import json
import math
from pathlib import Path
import threading
import time
from urllib.request import Request
from control_bus import open_bridge as urlopen

import rclpy
from lidar_rates import MappingSweeps
from lidar_motion import deskew
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.node import Node
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.time import Time
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, LaserScan, Range, Temperature

ROOT = Path(__file__).resolve().parent
TOPICS = json.loads((ROOT / 'ros-topics.json').read_text())
GEOMETRY = json.loads((ROOT / 'geometry.json').read_text())
FOOTPRINT = GEOMETRY['footprint']
FOOTPRINT_EDGES = list(zip(FOOTPRINT, FOOTPRINT[1:] + FOOTPRINT[:1]))
LIDAR_MOUNT = GEOMETRY['lidar']
TOKEN = (ROOT / 'ros-token').read_text().strip()
DASHBOARD = 'http://127.0.0.1:8090'

def in_footprint(x, y):
    return all((bx - ax) * (y - ay) - (by - ay) * (x - ax) <= 0
               for (ax, ay), (bx, by) in FOOTPRINT_EDGES)

class DemoBotSensors(Node):
    def __init__(self):
        super().__init__('demobot_sensors')
        types = {'camera': CompressedImage, 'lidar': LaserScan, 'cpu': Temperature, 'imu': Temperature}
        self.outputs = {
            key: self.create_publisher(types.get(key, Range), topic, qos_profile_sensor_data)
            for key, topic in TOPICS.items()
        }
        # Expire queued mapping samples within one turn of the fastest scanner.
        # No changes to the raw scan, proximity or controller delivery policies.
        mapping_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                                 lifespan=Duration(nanoseconds=80_000_000))
        self.slam_scan = self.create_publisher(LaserScan, '/demobot/slam_scan', mapping_qos)
        self.slam_inputs = {}
        self.slam_lock = threading.Lock()
        self.slam_latest_ns = self.slam_skipped = 0
        # The two I/O callbacks can both be waiting in long polls. Keep pose
        # timing independent and retain the middleware's original publication time.
        self.pose_group = MutuallyExclusiveCallbackGroup()
        self.create_subscription(PoseWithCovarianceStamped, '/pose', self.slam_pose,
                                 qos_profile_sensor_data, callback_group=self.pose_group)
        self.corrected = 0
        self.seen = {}
        self.mapping_sweeps = MappingSweeps()
        self.parked_anchor = None
        self.dense_scans = self.filled = self.scan_count = 0
        self.last_heartbeat = 0
        self.revision = 0
        # Independent callback groups, one request in flight per source.
        # Sensor reads long-poll for the next LiDAR/sonar sample.
        self.camera_group = MutuallyExclusiveCallbackGroup()
        self.create_timer(.05, self.publish_camera, callback_group=self.camera_group)
        self.create_timer(.0125, self.publish_samples)

    def publish(self, key, sample_id, msg, frame, stamp=None):
        msg.header.stamp = (self.get_clock().now() if stamp is None else stamp).to_msg()
        msg.header.frame_id = frame
        self.outputs[key].publish(msg)
        self.seen[key] = sample_id

    def publish_camera(self):
        previous = self.seen.get('camera', 0)
        try:
            with urlopen(DASHBOARD + '/api/camera.jpg?after=' + str(previous), timeout=.20) as response:
                if response.status == 204:
                    return
                frame = int(response.headers['X-Frame-Id'])
                captured = int(response.headers.get('X-Capture-Ms') or 0)
                data = response.read(1_000_001)
            if frame == previous or not 0 < len(data) <= 1_000_000:
                return
            result = CompressedImage()
            result.format = 'jpeg'
            result.data = data
            stamp = Time(nanoseconds=captured*1_000_000) if captured else None
            self.publish('camera', frame, result, 'camera_optical_frame', stamp)
        except (OSError, ValueError, TypeError):
            pass

    def slam_pose(self, message, info):
        # Only associate an actual map pose with an exact input timestamp.
        # The transform publisher also repeats and future-dates old results.
        callback_ns = time.time_ns()
        stamp = message.header.stamp
        ns = stamp.sec*1_000_000_000 + stamp.nanosec
        if message.header.frame_id != 'map':
            return
        with self.slam_lock:
            sample = self.slam_inputs.pop(ns, None)
        if sample is None:
            return
        sid, corrected, sent_ns = sample
        # Middleware source time belongs to the /pose publisher, while the
        # header is the original scan midpoint. A missing DDS timestamp must
        # not silently turn callback latency into solver latency.
        source = (info.get('source_timestamp') if isinstance(info, dict)
                  else getattr(info, 'source_timestamp', None))
        valid = isinstance(source, int) and ns <= sent_ns <= source <= callback_ns
        result_ms = f'{(source-ns)/1e6:.2f}' if valid else 'unknown'
        dispatch_ms = f'{(callback_ns-source)/1e6:.2f}' if valid else 'unknown'
        p = message.pose.pose
        yaw = 2*math.atan2(p.orientation.z,p.orientation.w)
        self.get_logger().info(f'SLAM pose scan={sid} stamp_ns={ns} deskew={corrected} '
                               f'pose=({p.position.x:.4f},{p.position.y:.4f},{yaw:.5f}) '
                               f'input_age_ms={(sent_ns-ns)/1e6:.2f} result_age_ms={result_ms} '
                               f'dispatch_ms={dispatch_ms} callback_age_ms={(callback_ns-ns)/1e6:.2f}')

    @staticmethod
    def bin_scan(message, points, bins, adjusted=None):
        message.ranges = [math.inf] * bins
        message.intensities = [0.] * bins
        for i,(angle, meters, quality) in enumerate(points):
            if any(start <= angle <= end for start, end in LIDAR_MOUNT['wheel_masks_deg']):
                continue
            if not message.range_min <= meters <= message.range_max:
                continue
            # Dashboard bearings increase clockwise viewed from above.
            yaw = math.radians(LIDAR_MOUNT['yaw_deg'] - angle)
            x = LIDAR_MOUNT['x'] + meters * math.cos(yaw)
            y = LIDAR_MOUNT['y'] + meters * math.sin(yaw)
            if in_footprint(x, y):
                continue
            # Apply the physical footprint and wheel masks to each original
            # return before any correction. A self-hit must stay excluded.
            if adjusted is not None:
                angle, meters, quality = adjusted[i]
                if not message.range_min <= meters <= message.range_max:
                    continue
            index = round((180 - angle) * bins / 360) % bins
            if meters < message.ranges[index]:
                message.ranges[index] = meters
                message.intensities[index] = float(quality)

    def publish_scan(self, scan, wall_restore=False, steady=None):
        message = LaserScan()
        bins = 720
        message.angle_min = -math.pi
        message.angle_increment = math.tau / bins
        message.angle_max = message.angle_min + (bins - 1) * message.angle_increment
        message.range_min = .12
        message.range_max = 12.
        self.bin_scan(message, scan['points'], bins)
        # Reordered angular bins describe one sweep at its acquisition midpoint.
        message.scan_time = float(scan['period'])
        self.publish('lidar', scan['id'], message, 'lidar_frame', Time(nanoseconds=round(scan['stamp'] * 1e9)))

        # The normal scan topic and the dashboard always retain every return.
        # During a parked graph load, localize using the same walls as the matcher.
        anchor = self.parked_anchor
        still = bool(steady and anchor and anchor[0]==steady[0] and not wall_restore and
                     0<=time.time()-scan['stamp']<.20 and
                     math.dist(anchor[1:3], steady[1:3])<=.005 and
                     abs(math.remainder(anchor[3]-steady[3],math.tau))<=.005)
        if not still:
            self.parked_anchor = steady
        extra = self.mapping_sweeps.update(scan,message.ranges,still)
        # Never change a published raw message or fuse a moving scan with
        # parked history. Use only an intact scan from the current session.
        corrected = None
        if steady is None and not wall_restore and 0 <= time.time()-scan['stamp'] < .20:
            corrected = deskew(scan, LIDAR_MOUNT)
            if corrected:
                adjusted = deepcopy(message)
                self.bin_scan(adjusted, scan['points'], bins, corrected)
                message = adjusted
                self.corrected += 1
        self.scan_count += 1
        if extra:
            self.dense_scans += 1
            self.filled += len(extra)
            message = deepcopy(message)
            for i,r in extra.items():
                message.ranges[i] = r
        if self.scan_count == 100:
            self.get_logger().info(f'LiDAR mapping: {self.dense_scans}/100 dense, {self.filled} filled bins, {self.corrected} deskewed')
            self.dense_scans = self.filled = self.scan_count = self.corrected = 0
        if wall_restore:
            message = deepcopy(message)
            for i, distance in enumerate(message.ranges):
                if distance < 1.25:
                    message.ranges[i] = math.nan
                    message.intensities[i] = 0.
        ns = message.header.stamp.sec*1_000_000_000 + message.header.stamp.nanosec
        # The dashboard coalesces sensor updates. Check freshness again HERE
        # after projection and deskew in case this thread was descheduled.
        sent_ns = time.time_ns()
        if ns <= self.slam_latest_ns or not 0 <= sent_ns-ns < 200_000_000:
            self.slam_skipped += 1
            self.mapping_sweeps.history.clear()
            self.parked_anchor = None
            if self.slam_skipped == 1 or self.slam_skipped % 100 == 0:
                self.get_logger().warning(f'SLAM skipped stale or repeated input count={self.slam_skipped} '
                                          f'scan={scan["id"]} age_ms={(sent_ns-ns)/1e6:.2f}')
            return
        self.slam_latest_ns = ns
        with self.slam_lock:
            self.slam_inputs[ns] = (scan['id'],bool(corrected),sent_ns)
            # Metadata only. Cover the observed multi-second solve stalls
            # even at 12 Hz without retaining any point clouds.
            if len(self.slam_inputs) > 256:
                self.slam_inputs.pop(next(iter(self.slam_inputs)))
        self.slam_scan.publish(message)

    def publish_range(self, channel, reading):
        msg = Range()
        msg.radiation_type = Range.ULTRASOUND
        msg.field_of_view = math.radians(40)
        msg.min_range, msg.max_range = .02, 4.5
        msg.range = reading['meters'] if reading['state'] == 'live' else math.inf
        key = f'ultrasonic_{channel}'
        self.publish(key, reading['id'], msg, f'{key}_frame')

    def publish_samples(self):
        try:
            request = Request(DASHBOARD + '/internal/sensors?after=' + str(self.revision),
                              headers={'Authorization': f'Bearer {TOKEN}'})
            with urlopen(request, timeout=.25) as response:
                data = json.load(response)
            self.revision = data['revision']
            lidar = data['lidar']
            if lidar['id'] and lidar['id'] != self.seen.get('lidar'):
                self.publish_scan(lidar, data.get('slam_wall_restore') is True, data.get('steady'))
            for channel, reading in data['ultrasonic'].items():
                if (reading['id'] and reading['state'] != 'unavailable'
                        and reading['id'] != self.seen.get(f'ultrasonic_{channel}')):
                    self.publish_range(channel, reading)
            thermal = data['thermal']
            for key, frame in [('cpu', 'pi_cpu_frame'), ('imu', 'imu_frame')]:
                sample_id = thermal[key + '_id']
                if sample_id and sample_id != self.seen.get(key):
                    msg = Temperature()
                    msg.temperature = thermal[key + '_c']
                    self.publish(key, sample_id, msg, frame)
            now = time.monotonic()
            if now - self.last_heartbeat > 2:
                request = Request(DASHBOARD + '/internal/ros', data=b'', headers={'Authorization': f'Bearer {TOKEN}'})
                with urlopen(request, timeout=.5):
                    self.last_heartbeat = now
        except (OSError, ValueError, KeyError):
            # Back off during dashboard startup or restart.
            time.sleep(.10)

def main():
    rclpy.init()
    node = DemoBotSensors()
    executor = MultiThreadedExecutor(num_threads=3)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()

if __name__ == '__main__':
    main()
