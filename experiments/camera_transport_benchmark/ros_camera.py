"""Publish Pinky's 5 FPS JPEG camera stream on its own ROS 2 topic."""

import argparse
from itertools import islice
import signal
from time import monotonic, monotonic_ns, time_ns

from protocol import ros_camera_topic
from stream_camera import camera_id, jpeg_frames, open_camera, stop_on_signal


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--robot-id", help="Unique Pinky ID, defaulting to its hotspot name")
    parser.add_argument("--frames", type=int, help="Stop after publishing this many camera frames")
    args = parser.parse_args()
    if args.frames is not None and args.frames < 1:
        parser.error("Choose a positive frame count")
    try:
        robot_id = camera_id(args.robot_id)
        topic = ros_camera_topic(robot_id)
    except ValueError as error:
        parser.error(str(error))

    import rclpy
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from rclpy.signals import SignalHandlerOptions
    from sensor_msgs.msg import CompressedImage

    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGHUP, stop_on_signal)
    signal.signal(signal.SIGTERM, stop_on_signal)
    node = rclpy.create_node(f"amo_camera_{robot_id}")
    try:
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        publisher = node.create_publisher(CompressedImage, topic, qos)
        discover_until = monotonic() + 25
        while not publisher.get_subscription_count():
            if monotonic() >= discover_until:
                raise RuntimeError(f"No AI Interface subscriber found on {topic}")
            rclpy.spin_once(node, timeout_sec=0.1)

        print(f"ROS 2 camera connected robot={robot_id} topic={topic}", flush=True)
        clock_origin = time_ns() - monotonic_ns()
        count = 0
        with open_camera() as camera:
            for image in islice(jpeg_frames(camera.stdout), args.frames):
                stamp = clock_origin + monotonic_ns()
                message = CompressedImage()
                message.header.stamp.sec, message.header.stamp.nanosec = divmod(stamp, 1_000_000_000)
                message.header.frame_id = f"{robot_id}/front_optical_frame"
                message.format = "jpeg"
                message.data = image
                publisher.publish(message)
                count += 1
                print(f"ROS 2 JPEG sent robot={robot_id} stamp={stamp} bytes={len(image)}", flush=True)
            if args.frames is None:
                raise RuntimeError(f"Camera stopped after {count} frames")
            if count != args.frames:
                raise RuntimeError(f"Camera stopped after {count}/{args.frames} frames")
        print(f"ROS 2 camera completed robot={robot_id} frames={count}", flush=True)
        return 0
    except KeyboardInterrupt:
        return 0
    except (OSError, RuntimeError, ValueError) as error:
        parser.exit(1, f"Pinky ROS 2 camera failed: {error}\n")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
