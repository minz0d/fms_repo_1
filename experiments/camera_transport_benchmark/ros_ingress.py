"""ROS 2 camera ingress owned by the AI Interface process."""

from functools import partial
from hashlib import blake2s
import logging
import math
import os
from threading import Thread
from time import monotonic, monotonic_ns, time_ns

import rclpy
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import CompressedImage

from protocol import ALL_VISIONS, MAX_IMAGE_BYTES, PREVIEW_ONLY, ros_camera_topic, validate_robot_id


BENCHMARK_TOPIC = "/amo_benchmark/pinky_camera/compressed"
NS_PER_SECOND = 1_000_000_000


class RosCameraIngress:
    def __init__(self, receiver):
        self.receiver = receiver
        self.interval = float(os.getenv("AMO_ROS_VISION_INTERVAL", "0"))
        if not math.isfinite(self.interval) or self.interval < 0:
            raise ValueError("AMO_ROS_VISION_INTERVAL must be nonnegative")
        self.epoch_offset = time_ns() - monotonic_ns()
        self.benchmark = os.getenv("AMO_ROS_BENCHMARK") == "1"
        self.topics = {
            robot_id: ros_camera_topic(robot_id)
            for robot_id in os.getenv("AMO_ROBOT_IDS", "pinky_de7b").replace(" ", "").split(",")
        }
        self.next_vision = {}

    def __enter__(self):
        rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
        self.node = rclpy.create_node("amo_ai_interface")
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        for robot_id, topic in self.topics.items():
            self.node.create_subscription(
                CompressedImage, topic, partial(self.receive, robot_id=robot_id), qos,
            )
            logging.info("AI Interface ROS camera ready robot=%s topic=%s", robot_id, topic)
        if self.benchmark:
            self.node.create_subscription(
                CompressedImage, BENCHMARK_TOPIC, self.receive, qos_profile_sensor_data,
            )
            logging.info("AI Interface ROS camera ready topic=%s epoch_offset_ns=%d", BENCHMARK_TOPIC, self.epoch_offset)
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

    def receive(self, message, *, robot_id=None):
        now = monotonic()
        stamp = message.header.stamp.sec * NS_PER_SECOND + message.header.stamp.nanosec
        if stamp <= 0 or not 0 < len(message.data) <= MAX_IMAGE_BYTES:
            return
        benchmark = robot_id is None
        source = message.header.frame_id
        if benchmark:
            try:
                robot_id = validate_robot_id(source.split("/", 1)[0] if source else "pinky_legacy")
            except ValueError:
                logging.warning("ROS camera rejected robot ID stamp=%d", stamp)
                return
        elif source != f"{robot_id}/front_optical_frame":
            logging.warning("ROS camera rejected header robot=%s stamp=%d", robot_id, stamp)
            return
        frame_id = blake2s(robot_id.encode("ascii"), digest_size=8).digest() + stamp.to_bytes(8, "big")
        image = bytes(message.data)
        route = ALL_VISIONS
        if benchmark:
            if now >= self.next_vision.get(robot_id, 0.0):
                self.next_vision[robot_id] = now + self.interval
            else:
                route = PREVIEW_ONLY

        def record_timing(completed_ns):
            if benchmark:
                delay_ms = (completed_ns + self.epoch_offset - stamp) / 1_000_000
                print(f"ROS 수신 stamp={stamp} bytes={len(image)} ms={delay_ms:.3f}", flush=True)
            logging.info("ROS live received frame=%s robot=%s stamp=%d", frame_id.hex(), robot_id, stamp)

        def complete(result):
            if benchmark:
                logging.info("ROS Vision confirmed stamp=%d ok=%s", stamp, result["ok"])
            elif "error" not in result:
                logging.info("ROS Vision confirmed robot=%s frame=%s ok=%s", robot_id, frame_id.hex(), result["ok"])

        try:
            self.receiver.accept_frame(frame_id, route, image, now, record_timing, "ROS image accepted",
                                       camera=("ros-benchmark" if benchmark else "ros", robot_id),
                                       sequence=stamp, complete=complete)
        except ValueError:
            logging.warning("ROS camera invalid image stamp=%d", stamp)
