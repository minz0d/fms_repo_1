"""Limit the user's keyboard Twist using fresh sign and floor observations."""

import argparse
import json
import math
import signal
from http.client import HTTPException
from threading import Event, Lock, Thread
from time import monotonic, sleep, time_ns

from drive_control_demo import PINKY_SPEEDS
from red_floor_drive import MAX_AGE_NS, RedFloorController, read_drive_state


REQUEST_TOPIC = "/pinky_teleop/cmd_vel_requested"
MOTOR_TOPIC = "/cmd_vel"
KEY_TIMEOUT = 0.55
VISION_TIMEOUT = 1.0
MAX_TURN = 0.45
STATUS_INTERVAL = 0.5


def limit_request(linear, turn, cap, *, key_age, vision_age, latch_straight=False):
    held_direction = latch_straight and turn == 0.0 and linear != 0.0
    if (key_age > KEY_TIMEOUT and not held_direction) or vision_age > VISION_TIMEOUT:
        return 0.0, 0.0
    if not math.isfinite(linear) or not math.isfinite(turn):
        return 0.0, 0.0
    speed = PINKY_SPEEDS[cap]
    return max(-speed, min(speed, linear)), max(-MAX_TURN, min(MAX_TURN, turn))


class DriveFeed:
    def __init__(self, url, near_height_px=None, after_loss=False):
        self.url = url
        self.read_state = read_drive_state
        self.controller = RedFloorController()
        if near_height_px is not None:
            from proximity_floor_drive import ProximityFloorController, read_proximity_state
            self.read_state = read_proximity_state
            self.controller = ProximityFloorController(near_height_px, after_loss=after_loss)
        self.forward_speed = 0.0
        self.stop = Event()
        self.lock = Lock()
        self.latest = None
        self.worker = Thread(target=self.poll, daemon=True)
        self.worker.start()

    def snapshot(self):
        with self.lock:
            return self.latest

    def set_forward_speed(self, speed):
        with self.lock:
            self.forward_speed = speed

    def poll(self):
        controller = self.controller
        previous_stamp = 0
        last_fresh = None
        while not self.stop.is_set():
            if last_fresh is not None and monotonic() - last_fresh > VISION_TIMEOUT:
                controller.invalidate()
                last_fresh = None
                with self.lock:
                    self.latest = None
            try:
                frame_id, captured_at, reading = self.read_state(self.url)
                age = time_ns() - captured_at
                if abs(age) <= MAX_AGE_NS and captured_at > previous_stamp:
                    if last_fresh is not None and monotonic() - last_fresh > VISION_TIMEOUT:
                        controller.invalidate()
                    with self.lock:
                        speed = self.forward_speed
                    command = controller.update(reading, speed)
                    previous_stamp = captured_at
                    last_fresh = monotonic()
                    with self.lock:
                        self.latest = (last_fresh, captured_at, frame_id, command)
            except (OSError, HTTPException, ValueError, TypeError, KeyError):
                pass
            self.stop.wait(0.12)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--url", required=True, help="Receiver's drive-state endpoint.")
    parser.add_argument("--latch-straight", action="store_true",
                        help="Keep straight travel active until the next keyboard command.")
    parser.add_argument("--near-height-px", type=int, help="Use calibrated sign proximity and the near floor band.")
    parser.add_argument("--after-loss", action="store_true", help="Apply 30 only after the confirmed near sign disappears.")
    args = parser.parse_args()
    if args.after_loss and args.near_height_px is None:
        parser.error("--after-loss requires --near-height-px")
    if args.near_height_px is not None and args.near_height_px <= 0:
        parser.error("--near-height-px must be positive")

    import rclpy
    from geometry_msgs.msg import Twist
    from rclpy.node import Node
    from rclpy.signals import SignalHandlerOptions

    class Gate(Node):
        def __init__(self, feed):
            super().__init__("pinky_floor_teleop_gate")
            self.feed = feed
            self.request = None
            self.last_status = None
            self.last_status_at = -math.inf
            self.motor = self.create_publisher(Twist, MOTOR_TOPIC, 1)
            self.keys = self.create_subscription(Twist, REQUEST_TOPIC, self.on_key, 1)
            self.tick = self.create_timer(0.05, self.publish)

        def on_key(self, request):
            self.request = (monotonic(), request.linear.x, request.angular.z)

        def publish(self):
            now = monotonic()
            sample = self.feed.snapshot()
            cap = 30
            vision_age = math.inf
            status = {"state": "vision_stale", "applied_limit_kmh": 30}
            if sample is not None:
                observed, captured, frame_id, command = sample
                vision_age = now - observed
                if vision_age <= VISION_TIMEOUT and abs(time_ns() - captured) <= MAX_AGE_NS:
                    cap = command["applied_limit_kmh"]
                    status = {
                        key: command[key] for key in (
                            "state", "zone", "floor", "floor_check", "detected_limit_kmh",
                            "pending_limit_kmh", "applied_limit_kmh",
                        )
                    }
                    status["frame_id"] = frame_id
                else:
                    vision_age = math.inf
            if (vision_age > VISION_TIMEOUT
                    or (args.latch_straight and self.request is not None
                        and self.keys.get_publisher_count() == 0)):
                self.request = None

            requested_at, linear, turn = self.request or (-math.inf, 0.0, 0.0)
            output = Twist()
            output.linear.x, output.angular.z = limit_request(
                linear, turn, cap, key_age=now - requested_at, vision_age=vision_age,
                latch_straight=args.latch_straight,
            )
            self.motor.publish(output)
            self.feed.set_forward_speed(output.linear.x)
            status.update({
                "applied_limit_kmh": cap,
                "cap_mps": PINKY_SPEEDS[cap],
                "requested_mps": linear,
                "sent_mps": output.linear.x,
                "sent_turn_rad_s": output.angular.z,
            })
            display_state = {key: value for key, value in status.items() if key != "frame_id"}
            if display_state != self.last_status or now - self.last_status_at >= STATUS_INTERVAL:
                print(json.dumps(status), flush=True)
                self.last_status = display_state
                self.last_status_at = now

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    stop = Event()
    signal.signal(signal.SIGTERM, lambda *_: stop.set())
    feed = DriveFeed(args.url, args.near_height_px, args.after_loss)
    node = Gate(feed)
    try:
        while not stop.is_set() and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        feed.stop.set()
        if rclpy.ok():
            for _ in range(3):
                node.motor.publish(Twist())
                sleep(0.05)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
