"""Publish the robot's sensor samples to ROS 2 with sensor-data QoS."""

import json
import math
from pathlib import Path
import time
from urllib.request import Request, urlopen

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, LaserScan, Range, Temperature

ROOT = Path(__file__).resolve().parent
TOPICS = json.loads((ROOT / 'ros-topics.json').read_text())
TOKEN = (ROOT / 'ros-token').read_text().strip()
DASHBOARD = 'http://127.0.0.1:8090'

class DemoBotSensors(Node):
    def __init__(self):
        super().__init__('demobot_sensors')
        types = {'camera': CompressedImage, 'lidar': LaserScan, 'cpu': Temperature, 'imu': Temperature}
        self.outputs = {
            key: self.create_publisher(types.get(key, Range), topic, qos_profile_sensor_data)
            for key, topic in TOPICS.items()
        }
        self.seen = {}
        self.last_heartbeat = 0
        self.create_timer(.1, self.publish_samples)

    def publish(self, key, sample_id, msg, frame):
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = frame
        self.outputs[key].publish(msg)
        self.seen[key] = sample_id

    def publish_camera(self):
        with urlopen(DASHBOARD + '/api/camera.jpg', timeout=.5) as response:
            result = CompressedImage()
            result.format = 'jpeg'
            result.data = response.read()
            self.publish('camera', int(response.headers['X-Frame-Id']), result, 'camera_optical_frame')

    def publish_scan(self, scan):
        message = LaserScan()
        bins = 720
        message.angle_min = -math.pi
        message.angle_increment = math.tau / bins
        message.angle_max = message.angle_min + (bins - 1) * message.angle_increment
        message.range_min = .05
        message.range_max = 12.
        message.ranges = [math.inf] * bins
        message.intensities = [0.] * bins
        for angle, meters, quality in scan['points']:
            if message.range_min <= meters <= message.range_max:
                # The SDK angles increase clockwise. ROS uses counterclockwise angles.
                index = round((180 - angle) * bins / 360) % bins
                if meters < message.ranges[index]:
                    message.ranges[index] = meters
                    message.intensities[index] = float(quality)
        self.publish('lidar', scan['id'], message, 'lidar_frame')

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
                self.publish_scan(lidar)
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
