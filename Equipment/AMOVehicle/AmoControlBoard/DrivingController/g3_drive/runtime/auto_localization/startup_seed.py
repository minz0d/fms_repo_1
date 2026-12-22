"""Seed AMCL once and confirm it with fresh stationary scans; no motor API."""
import math
import time

from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.time import Time
from std_srvs.srv import Empty

from match_core.scan_geometry import pose_xyyaw, yaw
from startup_inputs import angular


class Seeder:
    def __init__(self, node):
        self.node, self.generation = node, 0
        self.pub = node.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        self.sub = node.create_subscription(PoseWithCovarianceStamped, '/initialpose', self.on_initial, 10)
        self.client = node.create_client(Empty, '/request_nomotion_update')
        self.own_stamp, self.started, self.last_request = None, None, -math.inf
        self.request = None

    def on_initial(self, message):
        if self.node.stamp(message) != self.own_stamp:
            self.generation += 1

    def begin(self, pose, snapshot):
        self.pose, self.snapshot = tuple(pose), snapshot
        self.started, self.seed_generation = time.monotonic(), self.generation
        self.count, self.last_scan = 0, None
        message = PoseWithCovarianceStamped()
        message.header.frame_id = 'map'
        message.header.stamp = self.node.get_clock().now().to_msg()
        message.pose.pose.position.x, message.pose.pose.position.y = pose[:2]
        message.pose.pose.orientation.z = math.sin(pose[2] / 2)
        message.pose.pose.orientation.w = math.cos(pose[2] / 2)
        message.pose.covariance[0] = message.pose.covariance[7] = 0.03**2
        message.pose.covariance[35] = math.radians(5)**2
        self.own_stamp = self.node.stamp(message)
        self.pub.publish(message)

    def nudge(self):
        now = time.monotonic()
        if (now - self.last_request >= 1.0 and self.client.service_is_ready()
                and (self.request is None or self.request.done())):
            self.request = self.client.call_async(Empty.Request())
            self.last_request = now

    def check(self, engine):
        self.nudge()
        node = self.node
        if self.seed_generation != self.generation:
            return 'retry', 'initial_pose_changed_during_auto_startup', None, {}
        if not node.unchanged(self.snapshot):
            return 'retry', 'robot_or_sensor_state_changed_after_seed', None, {}
        if time.monotonic() - self.started > 20.0:
            return 'retry', 'amcl_confirmation_timeout', None, {}
        message = node.amcl
        if (not node.fresh('amcl', message) or node.stamp(message) < self.own_stamp
                or node.received.get('amcl', 0) < self.started):
            return 'wait', 'waiting_for_post_seed_amcl_pose', None, {}
        if (message.header.frame_id.lstrip('/') != 'map'
                or len(node.get_publishers_info_by_topic('/amcl_pose')) != 1):
            return 'wait', 'requires_one_map_frame_amcl_publisher', None, {}
        try:
            pose = pose_xyyaw(message.pose.pose)
            if math.dist(pose[:2], self.pose[:2]) > 0.04 or angular(pose[2], self.pose[2]) > 0.15:
                self.count = 0
                return 'wait', 'amcl_has_not_converged_to_global_candidate', pose, {}
            tf = node.tf.lookup_transform('map', 'base_footprint', Time()).transform
            tf_pose = (tf.translation.x, tf.translation.y, yaw(tf.rotation))
            if (math.dist(tf_pose[:2], pose[:2]) > 0.04
                    or angular(tf_pose[2], pose[2]) > 0.15):
                self.count = 0
                return 'wait', 'latest_amcl_tf_does_not_agree_with_pose', pose, {}
            scan = node.snapshot()
            if scan['stamp'] == self.last_scan:
                return 'wait', 'waiting_for_distinct_confirmation_scan', pose, {}
            self.last_scan = scan['stamp']
            fit = engine.check(scan['points'], scan['origin'], pose)
            if not fit.get('accepted'):
                self.count = 0
                return 'wait', 'post_seed_scan_fit_rejected:' + str(fit.get('reason', 'unknown')), pose, fit
            self.count += 1
            if self.count >= 3:
                return 'ready', 'automatic_initial_pose_confirmed', pose, fit
            return 'wait', f'confirming_fresh_scans:{self.count}/3', pose, fit
        except Exception as error:
            self.count = 0
            return 'wait', 'waiting_for_amcl_tf_or_scan:' + str(error), None, {}
