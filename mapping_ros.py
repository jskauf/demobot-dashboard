"""Wheel odometry, SLAM map delivery, and DemoBot's sensor transforms."""

from base64 import b64encode
import json
import math
from pathlib import Path
import time
from urllib.request import Request, urlopen
import zlib

from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import OccupancyGrid, Odometry
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from tf2_ros import Buffer, StaticTransformBroadcaster, TransformBroadcaster, TransformException, TransformListener

ROOT = Path(__file__).resolve().parent
GEOMETRY = json.loads((ROOT / 'geometry.json').read_text())
TOKEN = (ROOT / 'ros-token').read_text().strip()
DASHBOARD = 'http://127.0.0.1:8090'

def set_yaw(rotation, yaw):
    rotation.z = math.sin(yaw / 2)
    rotation.w = math.cos(yaw / 2)

def get_yaw(rotation):
    return math.atan2(
        2 * (rotation.w * rotation.z + rotation.x * rotation.y),
        1 - 2 * (rotation.y * rotation.y + rotation.z * rotation.z),
    )

class DemoBotMapping(Node):
    def __init__(self):
        super().__init__('demobot_mapping')
        self.tf = TransformBroadcaster(self)
        self.static_tf = StaticTransformBroadcaster(self)
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.odom = self.create_publisher(Odometry, '/demobot/odom', 10)
        self.create_subscription(
            OccupancyGrid, '/map', self.receive_map,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        self.pending_map = None
        self.x = self.y = self.heading = 0.0
        self.linear_speed = self.turn_speed = 0.0
        self.clock_time = time.monotonic()
        self.last_speed = 0.0
        self.publish_sensor_frames()
        self.create_timer(.19, self.read_wheels)
        self.create_timer(.035, self.update_odometry)
        self.create_timer(.25, self.update_dashboard)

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

    def read_wheels(self):
        try:
            with urlopen(DASHBOARD + '/api/drive/status', timeout=.12) as response:
                status = json.load(response)
            if status['online'] and len(status['rpm']) == 2:
                speed_per_rpm = math.tau * GEOMETRY['wheel_radius_m'] / 60
                left, right = [rpm * speed_per_rpm for rpm in status['rpm']]
                self.linear_speed = (left + right) / 2
                self.turn_speed = (right - left) / GEOMETRY['wheel_track_m']
                self.last_speed = time.monotonic()
                return
        except (OSError, ValueError, KeyError):
            pass

    def update_odometry(self):
        now = time.monotonic()
        dt = min(now - self.clock_time, .18)
        self.clock_time = now
        if now - self.last_speed > .7:
            self.linear_speed = self.turn_speed = 0.0
        heading_change = self.turn_speed * dt
        mid_heading = self.heading + heading_change / 2
        self.x += self.linear_speed * math.cos(mid_heading) * dt
        self.y += self.linear_speed * math.sin(mid_heading) * dt
        self.heading = (self.heading + heading_change + math.pi) % math.tau - math.pi

        stamp = self.get_clock().now().to_msg()
        transform = TransformStamped()
        transform.header.stamp, transform.header.frame_id = stamp, 'odom'
        transform.child_frame_id = 'base_link'
        transform.transform.translation.x = self.x
        transform.transform.translation.y = self.y
        set_yaw(transform.transform.rotation, self.heading)
        self.tf.sendTransform(transform)

        message = Odometry()
        message.header = transform.header
        message.child_frame_id = transform.child_frame_id
        message.pose.pose.position.x = self.x
        message.pose.pose.position.y = self.y
        message.pose.pose.orientation = transform.transform.rotation
        message.twist.twist.linear.x = self.linear_speed
        message.twist.twist.angular.z = self.turn_speed
        self.odom.publish(message)

    def receive_map(self, grid):
        self.pending_map = grid

    def map_payload(self, grid):
        origin = grid.info.origin
        return {
            'width': grid.info.width,
            'height': grid.info.height,
            'resolution': grid.info.resolution,
            'origin': [origin.position.x, origin.position.y, get_yaw(origin.orientation)],
            'cells': b64encode(zlib.compress(grid.data.tobytes(), level=2)).decode(),
        }

    def update_dashboard(self):
        pose = None
        try:
            transform = self.buffer.lookup_transform('map', 'base_link', Time()).transform
            pose = [transform.translation.x, transform.translation.y, get_yaw(transform.rotation)]
        except TransformException:
            pass

        data = {'pose': pose, 'wheels_online': time.monotonic() - self.last_speed <= .7}
        if self.pending_map is not None:
            data['map'] = self.map_payload(self.pending_map)
        request = Request(
            DASHBOARD + '/internal/mapping', data=json.dumps(data, separators=(',', ':')).encode(),
            headers={'Content-Type': 'application/json', 'Authorization': f'Bearer {TOKEN}'},
        )
        try:
            with urlopen(request, timeout=.5):
                self.pending_map = None
        except OSError:
            pass

def main():
    rclpy.init()
    node = DemoBotMapping()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()

if __name__ == '__main__':
    main()
