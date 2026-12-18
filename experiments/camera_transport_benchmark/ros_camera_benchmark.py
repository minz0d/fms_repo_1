"""Send Pinky camera JPEGs over ROS 2 and timestamp their arrival."""

import argparse
from itertools import islice
from pathlib import Path
import re
import socket
import subprocess
from threading import Event, Thread
from time import monotonic, monotonic_ns, time_ns

from preview_server import LatestFrame, PreviewServer
from protocol import CLOCK_PROBE, CLOCK_PROBE_MAGIC, CLOCK_REPLY, CLOCK_REPLY_MAGIC, validate_robot_id
from stream_camera import CAMERA_FPS, jpeg_frames
from udp_latency import NS_PER_MS, NS_PER_SECOND, UDPLatency, format_latency


TOPIC = "/amo_benchmark/pinky_camera/compressed"


def clock_responder(sock, stopped):
    while not stopped.is_set():
        try:
            packet, address = sock.recvfrom(CLOCK_PROBE.size + 1)
        except TimeoutError:
            continue
        received = monotonic_ns()
        if len(packet) != CLOCK_PROBE.size:
            continue
        magic, sent = CLOCK_PROBE.unpack(packet)
        if magic == CLOCK_PROBE_MAGIC:
            sock.sendto(CLOCK_REPLY.pack(CLOCK_REPLY_MAGIC, sent, received, monotonic_ns()), address)


def publish(args, node, rclpy, message_type, qos):
    identity = Path("/etc/hostapd/hostapd.conf").read_text()
    match = re.search(r"(?m)^ssid=([^\r\n]+)$", identity)
    actual_ssid = match.group(1) if match else None
    if actual_ssid != args.expected_pinky_ssid:
        raise RuntimeError(f"Expected {args.expected_pinky_ssid}, but the configured Pinky hotspot is {actual_ssid}")
    robot_id = validate_robot_id(actual_ssid)
    publisher = node.create_publisher(message_type, TOPIC, qos)
    discovery_deadline = monotonic() + 25
    while not publisher.get_subscription_count():
        if monotonic() >= discovery_deadline:
            raise RuntimeError("ROS 2 camera subscriber was not discovered")
        rclpy.spin_once(node, timeout_sec=0.1)
    print(f"ROS 카메라 발행 준비 topic={TOPIC}", flush=True)
    with UDPLatency((args.host, args.clock_port)) as calibration:
        camera = subprocess.Popen([
            "rpicam-vid", "--nopreview", "--timeout", "0", "--width", "640", "--height", "480",
            "--rotation", "180", "--framerate", str(CAMERA_FPS), "--codec", "mjpeg", "--flush", "--output", "-",
        ], stdout=subprocess.PIPE)
        count = 0
        try:
            for jpeg in islice(jpeg_frames(camera.stdout), args.frames):
                message = message_type()
                message.format = "jpeg"
                message.header.frame_id = f"{robot_id}/front_optical_frame"
                message.data = jpeg
                clock = calibration.clock
                sent_ns = monotonic_ns()
                stamp = sent_ns + clock.offset_ns + args.epoch_offset
                message.header.stamp.sec, message.header.stamp.nanosec = divmod(stamp, NS_PER_SECOND)
                publisher.publish(message)
                count += 1
                print(f"ROS 송신 stamp={stamp} bytes={len(jpeg)} clock_error_ms={clock.uncertainty_ns / NS_PER_MS:.3f}",
                      flush=True)
            if count != args.frames:
                raise RuntimeError(f"Camera ended after {count}/{args.frames} frames")
            print(f"ROS 카메라 송신 완료 {count}장", flush=True)
        finally:
            camera.stdout.close()
            if camera.poll() is None:
                camera.terminate()
                try:
                    camera.wait(timeout=3)
                except subprocess.TimeoutExpired:
                    camera.kill()
                    camera.wait()


def receive(args, node, rclpy, message_type, qos):
    stopped = Event()
    preview = LatestFrame()
    stamps = set()
    epoch_offset = time_ns() - monotonic_ns()

    def got_image(message):
        received_ns = monotonic_ns()
        stamp = message.header.stamp.sec * NS_PER_SECOND + message.header.stamp.nanosec
        if stamp in stamps:
            return
        stamps.add(stamp)
        latency = (received_ns + epoch_offset - stamp) / NS_PER_MS
        image = bytes(message.data)
        print(f"ROS 수신 stamp={stamp} bytes={len(image)} ms={latency:.3f}", flush=True)
        preview.publish(image)

    node.create_subscription(message_type, TOPIC, got_image, qos)
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as clock, \
            PreviewServer(("127.0.0.1", args.preview_port), preview) as server:
        clock.bind((args.bind, args.clock_port))
        clock.settimeout(0.15)
        clock_thread = Thread(target=clock_responder, args=(clock, stopped), daemon=True)
        preview_thread = Thread(target=server.serve_forever, daemon=True)
        clock_thread.start()
        preview_thread.start()
        print(f"ROS 카메라 수신 준비 topic={TOPIC} epoch_offset_ns={epoch_offset}", flush=True)
        try:
            deadline = monotonic() + args.timeout
            while rclpy.ok() and len(stamps) < args.frames and monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.1)
        finally:
            stopped.set()
            clock_thread.join()
            server.shutdown()
    print(f"ROS 카메라 구독 종료 {len(stamps)}장", flush=True)


def summarize(sender, receiver):
    sent = {}
    received = {}
    for line in sender.read_text().splitlines():
        if match := re.fullmatch(r"ROS 송신 stamp=(\d+) bytes=(\d+) clock_error_ms=([\d.]+)", line):
            stamp, size, uncertainty = match.groups()
            sent[stamp] = int(size), float(uncertainty)
    for line in receiver.read_text().splitlines():
        if match := re.fullmatch(r"ROS 수신 stamp=(\d+) bytes=(\d+) ms=(-?[\d.]+)", line):
            stamp, size, latency = match.groups()
            if stamp in sent and int(size) == sent[stamp][0]:
                received.setdefault(stamp, float(latency))
    print(f"ROS 2 송신 {len(sent)}장 / 수신 및 지연 측정 {len(received)}장 / 미수신 {len(sent.keys() - received.keys())}장")
    if not received:
        raise SystemExit("No matching ROS camera observations")
    print(format_latency(list(received.values())))
    print(f"시계 보정 기준 오차 추정 최대 ±{max(sent[stamp][1] for stamp in received):.3f} ms")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    modes = parser.add_subparsers(dest="mode", required=True)
    sender = modes.add_parser("publish")
    sender.add_argument("--host", required=True)
    sender.add_argument("--expected-pinky-ssid", required=True)
    sender.add_argument("--epoch-offset", type=int, required=True)
    subscriber = modes.add_parser("receive")
    subscriber.add_argument("--bind", required=True)
    subscriber.add_argument("--preview-port", type=int, default=18154)
    subscriber.add_argument("--timeout", type=float, default=105)
    for mode in (sender, subscriber):
        mode.add_argument("--clock-port", type=int, default=15154)
        mode.add_argument("--frames", type=int, default=300)
    summary = modes.add_parser("summary")
    summary.add_argument("sender_log", type=Path)
    summary.add_argument("receiver_log", type=Path)
    args = parser.parse_args()
    if args.mode == "summary":
        summarize(args.sender_log, args.receiver_log)
        return
    if args.frames < 1:
        parser.error("Choose a positive frame count")

    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import CompressedImage

    rclpy.init(args=[])
    node = rclpy.create_node(f"amo_camera_benchmark_{args.mode}")
    try:
        if args.mode == "publish":
            publish(args, node, rclpy, CompressedImage, qos_profile_sensor_data)
        else:
            receive(args, node, rclpy, CompressedImage, qos_profile_sensor_data)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
