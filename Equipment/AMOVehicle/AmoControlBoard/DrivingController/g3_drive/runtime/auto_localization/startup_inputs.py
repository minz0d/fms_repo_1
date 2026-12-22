"""ROS input capture for startup-only global localization; no motor commands."""
import math
import os
from pathlib import Path
import time

from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from PIL import Image
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener
import yaml

from match_core.scan_geometry import pose_xyyaw, scan_in_base, yaw


def angular(a, b):
    return abs((a - b + math.pi) % (2 * math.pi) - math.pi)


class Inputs(Node):
    def __init__(self, map_yaml, run_id):
        super().__init__('amode_e086_startup_localization')
        self.map_yaml, self.run_id = Path(map_yaml).expanduser().resolve(), run_id
        meta = yaml.safe_load(self.map_yaml.read_text())
        image = Path(meta['image']).expanduser()
        if not image.is_absolute():
            image = self.map_yaml.parent / image
        with Image.open(image) as source:
            width, height = source.size
        self.expected = (width, height, float(meta['resolution']), list(meta['origin']))
        self.grid, self.map_error, self.map_version = None, 'waiting_for_map', 0
        self.messages, self.received = {}, {}
        self.epoch, self.anchor = 0, None
        self.stable_since, self.last_health, self.last_publishers = time.monotonic(), '', 0.0
        self.publisher_error, self.amcl = '', None
        self.manual_proposal, self.manual_reason = None, ''
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.status_pub = self.create_publisher(String, '/amode/localization_status', latched)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, latched)
        self.create_subscription(LaserScan, '/scan', lambda m: self.store('scan', m), qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odom', self.on_odom, qos_profile_sensor_data)
        # e086 had /wheel/odom (wheels) and /odom (EKF). Robots with one odometry topic
        # (plain pinky_bringup) set AMODE_WHEEL_TOPIC=/odom: the same stillness check, one source.
        self.wheel_topic = os.environ.get('AMODE_WHEEL_TOPIC', '/wheel/odom')
        self.create_subscription(Odometry, self.wheel_topic, self.on_wheel, qos_profile_sensor_data)
        self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self.on_amcl, 10)
        self.create_subscription(PoseWithCovarianceStamped, '/amode/manual_initialpose', self.on_manual, 10)

    def on_manual(self, message):
        try:
            age = (self.get_clock().now().nanoseconds - self.stamp(message)) / 1e9
            covariance = message.pose.covariance
            if message.header.frame_id.lstrip('/') != 'map' or not self.stamp(message):
                raise ValueError('manual_initial_pose_requires_map_frame_and_timestamp')
            if not -0.10 <= age <= 2.0:
                raise ValueError('manual_initial_pose_timestamp_is_stale')
            if len(covariance) != 36 or not all(math.isfinite(v) for v in covariance):
                raise ValueError('manual_initial_pose_covariance_is_invalid')
            pose = pose_xyyaw(message.pose.pose)
            if self.health():
                raise ValueError('manual_initial_pose_requires_fresh_stationary_sensors')
            self.epoch += 1
            self.manual_proposal = {'pose': pose, 'stamp': self.stamp(message),
                                    'received': time.monotonic(), 'epoch': self.epoch,
                                    'map_version': self.map_version}
            self.manual_reason = 'manual_initial_pose_pending_scan_check'
        except (ValueError, TypeError) as error:
            self.manual_reason = str(error)
            self.get_logger().warning(self.manual_reason)

    def store(self, name, message):
        self.messages[name], self.received[name] = message, time.monotonic()

    def on_map(self, message):
        try:
            info = message.info
            origin = pose_xyyaw(info.origin)
            width, height, resolution, target_origin = self.expected
            if message.header.frame_id.lstrip('/') != 'map':
                raise ValueError('map_frame_must_be_map')
            if (info.width != width or info.height != height
                    or abs(info.resolution - resolution) > 1e-8
                    or math.hypot(origin[0] - target_origin[0], origin[1] - target_origin[1]) > 1e-5
                    or angular(origin[2], target_origin[2]) > 1e-5):
                raise ValueError('selected_map_metadata_mismatch')
            if len(message.data) != width * height:
                raise ValueError('invalid_map_data_size')
            grid = {'width': width, 'height': height, 'resolution': resolution,
                    'origin': list(origin), 'data': list(message.data)}
            if self.grid != grid:
                self.map_version += 1
                self.epoch += 1
                self.grid = grid
            self.map_error = ''
        except (ValueError, TypeError, IndexError) as error:
            self.map_error = str(error)
            self.epoch += 1

    def motion(self, message):
        v = message.twist.twist
        values = (v.linear.x, v.linear.y, v.angular.z)
        return (not all(math.isfinite(x) for x in values)
                or math.hypot(v.linear.x, v.linear.y) > 0.01 or abs(v.angular.z) > 0.03)

    def invalidate_motion(self):
        self.stable_since = time.monotonic()
        self.epoch += 1

    def on_odom(self, message):
        self.store('odom', message)
        try:
            pose = pose_xyyaw(message.pose.pose)
            if self.anchor is None:
                self.anchor = pose
                self.invalidate_motion()
            if (self.motion(message) or math.dist(pose[:2], self.anchor[:2]) >= 0.01
                    or angular(pose[2], self.anchor[2]) >= 0.03):
                self.anchor = pose
                self.invalidate_motion()
        except ValueError:
            self.invalidate_motion()

    def on_wheel(self, message):
        self.store('wheel', message)
        if self.motion(message):
            self.invalidate_motion()

    def on_amcl(self, message):
        self.amcl = message
        self.received['amcl'] = time.monotonic()

    def stamp(self, message):
        return message.header.stamp.sec * 1_000_000_000 + message.header.stamp.nanosec

    def fresh(self, name, message):
        if message is None or not self.stamp(message):
            return False
        age = (self.get_clock().now().nanoseconds - self.stamp(message)) / 1e9
        return -0.10 <= age <= 0.75 and time.monotonic() - self.received.get(name, 0) <= 0.75

    def health(self):
        now = time.monotonic()
        if now - self.last_publishers > 0.5:
            self.last_publishers = now
            self.publisher_error = ''
            for topic in dict.fromkeys(('/map', '/scan', '/odom', self.wheel_topic)):
                if len(self.get_publishers_info_by_topic(topic)) != 1:
                    self.publisher_error = 'requires_one_publisher:' + topic
                    break
        reason = self.map_error or self.publisher_error
        for name in ('scan', 'odom', 'wheel'):
            if not reason and not self.fresh(name, self.messages.get(name)):
                reason = 'waiting_for_fresh_' + name
        if reason and reason != self.last_health:
            self.invalidate_motion()
        self.last_health = reason
        if not reason and now - self.stable_since < 1.0:
            reason = 'waiting_for_stationary_robot'
        return reason

    def snapshot(self):
        reason = self.health()
        if reason:
            raise ValueError(reason)
        scan = self.messages['scan']
        transform = self.tf.lookup_transform('base_footprint', scan.header.frame_id, Time())
        points, origin = scan_in_base(scan, transform.transform, maximum=4.0, beams=180)
        if len(points) < 30:
            raise ValueError('too_few_valid_lidar_points')
        return {'points': points, 'origin': origin, 'stamp': self.stamp(scan),
                'epoch': self.epoch, 'map_version': self.map_version,
                'odom_pose': pose_xyyaw(self.messages['odom'].pose.pose)}

    def unchanged(self, snapshot):
        return (not self.health() and snapshot['epoch'] == self.epoch
                and snapshot['map_version'] == self.map_version)
