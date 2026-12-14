"""Publish Pinky's 5 FPS JPEG camera stream on its own ROS 2 topic."""

import argparse
from itertools import islice
import json
import signal
from time import monotonic, monotonic_ns, time_ns

from common.protocol import ros_camera_topic, ros_lane_topic
from pinky.capture import camera_id, jpeg_frames, open_camera, stop_on_signal


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--robot-id", help="Unique Pinky ID, defaulting to its hotspot name")
    parser.add_argument("--frames", type=int, help="Stop after publishing this many camera frames")
    parser.add_argument("--lane-results", action="store_true", help="Print the lane result returned to this Pinky")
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
    from std_msgs.msg import String

    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGHUP, stop_on_signal)
    signal.signal(signal.SIGTERM, stop_on_signal)
    node = rclpy.create_node(f"amo_camera_{robot_id}")
    try:
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        publisher = node.create_publisher(CompressedImage, topic, qos)
        first_stamp = last_stamp = last_result_stamp = 0

        def on_lane(message):
            nonlocal last_result_stamp
            try:
                output = json.loads(message.data)
                stamp = output["camera_stamp_ns"]
                if (output["robot_id"] != robot_id or not isinstance(stamp, int)
                        or not first_stamp or not first_stamp <= stamp <= last_stamp
                        or stamp <= last_result_stamp or not isinstance(output["lane"], dict)):
                    return
            except (KeyError, TypeError, ValueError):
                return
            last_result_stamp = stamp
            print(f"Pinky 차선 결과 {json.dumps(output, ensure_ascii=False)}", flush=True)

        lane_sub = node.create_subscription(String, ros_lane_topic(robot_id), on_lane, qos) if args.lane_results else None
        discover_until = monotonic() + 25
        while not publisher.get_subscription_count() or (lane_sub is not None and not lane_sub.get_publisher_count()):
            if monotonic() >= discover_until:
                raise RuntimeError("Could not discover the AI Interface. Check ROS domain and --lane-results settings.")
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
                if not first_stamp:
                    first_stamp = stamp
                last_stamp = stamp
                publisher.publish(message)
                if lane_sub is not None:
                    rclpy.spin_once(node, timeout_sec=0.0)
                count += 1
                print(f"ROS 2 JPEG sent robot={robot_id} stamp={stamp} bytes={len(image)}", flush=True)
            if args.frames is None:
                raise RuntimeError(f"Camera stopped after {count} frames")
            if count != args.frames:
                raise RuntimeError(f"Camera stopped after {count}/{args.frames} frames")
        if lane_sub is not None:
            drain_until = monotonic() + 3.5
            while last_result_stamp < last_stamp and monotonic() < drain_until:
                rclpy.spin_once(node, timeout_sec=0.05)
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
