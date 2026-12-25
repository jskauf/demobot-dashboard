"""Publish the robot's sensor samples to ROS 2 with sensor-data QoS."""

import json
import math
from pathlib import Path
import time
from urllib.request import Request, urlopen

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.qos import qos_profile_sensor_data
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
        self.slam_scan = self.create_publisher(LaserScan, '/demobot/slam_scan', qos_profile_sensor_data)
        self.seen = {}
        self.last_heartbeat = 0
        self.create_timer(.065, self.publish_samples)

    def publish(self, key, sample_id, msg, frame, stamp=None):
        msg.header.stamp = (self.get_clock().now() if stamp is None else stamp).to_msg()
        msg.header.frame_id = frame
        self.outputs[key].publish(msg)
        self.seen[key] = sample_id

    def publish_camera(self):
        with urlopen(DASHBOARD + '/api/camera.jpg', timeout=.5) as response:
            result = CompressedImage()
            result.format = 'jpeg'
            result.data = response.read()
            self.publish('camera', int(response.headers['X-Frame-Id']), result, 'camera_optical_frame')

    def publish_scan(self, scan, wall_restore=False):
        message = LaserScan()
        bins = 720
        message.angle_min = -math.pi
        message.angle_increment = math.tau / bins
        message.angle_max = message.angle_min + (bins - 1) * message.angle_increment
        message.range_min = .12
        message.range_max = 12.
        message.ranges = [math.inf] * bins
        message.intensities = [0.] * bins
        for angle, meters, quality in scan['points']:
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
            index = round((180 - angle) * bins / 360) % bins
            if meters < message.ranges[index]:
                message.ranges[index] = meters
                message.intensities[index] = float(quality)
        # Reordered angular bins describe one sweep at its acquisition midpoint.
        message.scan_time = float(scan['period'])
        self.publish('lidar', scan['id'], message, 'lidar_frame', Time(nanoseconds=round(scan['stamp'] * 1e9)))

        # The normal scan topic and the dashboard always retain every return.
        # During a parked graph load, localize using the same walls as the matcher.
        if wall_restore:
            from copy import deepcopy
            message = deepcopy(message)
            for i, distance in enumerate(message.ranges):
                if distance < 1.25:
                    message.ranges[i] = math.nan
                    message.intensities[i] = 0.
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
            with urlopen(DASHBOARD + '/api/telemetry', timeout=.5) as response:
                data = json.load(response)
            now = time.monotonic()
            if now - self.last_heartbeat > 2:
                request = Request(DASHBOARD + '/internal/ros', data=b'', headers={'Authorization': f'Bearer {TOKEN}'})
                with urlopen(request, timeout=.5):
                    self.last_heartbeat = now
            lidar = data['lidar']
            if lidar['id'] and lidar['id'] != self.seen.get('lidar'):
                self.publish_scan(lidar, data.get('slam_wall_restore') is True)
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
            if data['camera']['id'] and data['camera']['id'] != self.seen.get('camera'):
                self.publish_camera()
        except (OSError, ValueError):
            pass

def main():
    rclpy.init()
    node = DemoBotSensors()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()

if __name__ == '__main__':
    main()
