"""ROS 2 camera ingress owned by the AI Interface process."""

from functools import partial
from hashlib import blake2s
import json
import logging
import os
from threading import Thread
from time import monotonic

import rclpy
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import String

from common.protocol import ALL_VISIONS, MAX_IMAGE_BYTES, ros_camera_topic, ros_lane_topic


NS_PER_SECOND = 1_000_000_000


class RosCameraIngress:
    def __init__(self, receiver):
        self.receiver = receiver
        self.lane_results = os.getenv("AMO_PINKY_LANE_RESULTS") == "1"
        self.lane_publishers = {}
        self.topics = {
            robot_id: ros_camera_topic(robot_id)
            for robot_id in os.getenv("AMO_ROBOT_IDS", "pinky_de7b").replace(" ", "").split(",")
        }

    def __enter__(self):
        rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
        self.node = rclpy.create_node("amo_ai_interface")
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        for robot_id, topic in self.topics.items():
            self.node.create_subscription(
                CompressedImage, topic, partial(self.receive, robot_id=robot_id), qos,
            )
            logging.info("AI Interface ROS camera ready robot=%s topic=%s", robot_id, topic)
            if self.lane_results:
                lane_topic = ros_lane_topic(robot_id)
                self.lane_publishers[robot_id] = self.node.create_publisher(String, lane_topic, qos)
                logging.info("AI Interface ROS lane output ready robot=%s topic=%s", robot_id, lane_topic)
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.node)
        self.thread = Thread(target=self.spin, daemon=True)
        self.thread.start()
        return self

    def spin(self):
        try:
            self.executor.spin()
        except ExternalShutdownException:
            pass

    def __exit__(self, exc_type, value, traceback):
        self.executor.shutdown()
        self.thread.join()
        self.node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

    def receive(self, message, *, robot_id):
        now = monotonic()
        stamp = message.header.stamp.sec * NS_PER_SECOND + message.header.stamp.nanosec
        if stamp <= 0 or not 0 < len(message.data) <= MAX_IMAGE_BYTES:
            return
        if message.header.frame_id != f"{robot_id}/front_optical_frame":
            logging.warning("ROS camera rejected header robot=%s stamp=%d", robot_id, stamp)
            return
        frame_id = blake2s(robot_id.encode("ascii"), digest_size=8).digest() + stamp.to_bytes(8, "big")
        image = bytes(message.data)

        def record_timing(_completed_ns):
            logging.info("ROS live received frame=%s robot=%s stamp=%d", frame_id.hex(), robot_id, stamp)

        def complete(result):
            if "error" not in result:
                logging.info("ROS Vision confirmed robot=%s frame=%s ok=%s", robot_id, frame_id.hex(), result["ok"])
            publisher = self.lane_publishers.get(robot_id)
            if publisher is not None:
                lane = result.get("results", {}).get("1", {}).get("lane")
                if lane is not None:
                    output = {"robot_id": robot_id, "frame_id": frame_id.hex(),
                              "camera_stamp_ns": stamp, "lane": lane}
                    publisher.publish(String(data=json.dumps(output, separators=(",", ":"))))

        try:
            self.receiver.accept_frame(frame_id, ALL_VISIONS, image, now, record_timing, "ROS image accepted",
                                       camera=("ros", robot_id), sequence=stamp, complete=complete)
        except ValueError:
            logging.warning("ROS camera invalid image stamp=%d", stamp)
