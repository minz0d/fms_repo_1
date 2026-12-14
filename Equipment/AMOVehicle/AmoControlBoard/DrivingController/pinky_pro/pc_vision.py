"""Laptop observer, recorder and operator lease for the Pinky Pro."""

import json
import math
import os
from queue import Empty, Full, Queue
from threading import Condition, Event, Thread
from time import monotonic, sleep

import cv2
import numpy as np
import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import CompressedImage
from settings import CAMERA, CAMERA_X_M, HEIGHT, MAX_AGE_NS, NOSE_M, ROBOT, WIDTH
from settings import NS as NAMESPACE
from std_msgs.msg import Bool, String

TITLE = 'AMoDE | Pinky Pro Autodrive'
HEADER_HEIGHT = 232
ACTIVE_AGE_S = MAX_AGE_NS / 1e9
RECORD_WAIT_S = 0.40
RESEND_S = 0.05
COLORS = {'RED': (45, 56, 242), 'YELLOW': (55, 232, 253), 'GREEN': (96, 222, 75)}
LIVE_QOS = QoSProfile(
    depth=1,
    reliability=QoSReliabilityPolicy.BEST_EFFORT,
    durability=QoSDurabilityPolicy.VOLATILE,
)


def encoded(data):
    return String(data=json.dumps(data, allow_nan=False, separators=(',', ':')))


class Session:
    def __init__(
        self,
    ):
        self.condition = Condition()
        self.finish = Event()

        self.record_until = None
        self.frames = Queue(maxsize=32)
        self.latest_camera = self.latest_result = self.status = None
        self.last_gui = 0.0
        self.results = {}
        self.accepted = {}
        self.status_log = None
        self.armed = False
        self.drive_closed = False
        self.inference_fault = None
        self.stop_reason = 'OBSERVER_EXIT'
        self.last_stamp = self.ready_stamps = self.received = self.recorded = (
            self.inferred
        ) = 0

    def recording_open(self, now):
        return not self.finish.is_set() and (
            self.record_until is None or now < self.record_until
        )

    def healthy(self, now):
        camera, result, status = self.latest_camera, self.latest_result, self.status
        return bool(
            camera
            and result
            and self.operator_link_healthy(now)
            and now - camera[1] <= ACTIVE_AGE_S
            and now - result[1] <= ACTIVE_AGE_S
            and abs(camera[0] - status[0]['robot_epoch_ns']) <= MAX_AGE_NS
        )

    def operator_link_healthy(self, now):
        return bool(
            self.status
            and not self.finish.is_set()
            and now - self.last_gui <= ACTIVE_AGE_S
            and now - self.status[1] <= ACTIVE_AGE_S
        )

    def stop(self, reason):
        with self.condition:
            if not self.finish.is_set() and self.stop_reason == 'OBSERVER_EXIT':
                self.stop_reason = reason
            self.armed = False
            self.finish.set()
            self.condition.notify_all()


class SignalObserver:
    def __init__(self, session, token, arm_allowed):
        self.session = session
        self.token = token
        self.arm_allowed = arm_allowed
        self.counter = 0
        self.last_echo = self.last_vision_stamp = None
        self.last_echo_send = self.last_vision_send = 0.0
        self.camera_gid = self.status_gid = None
        self.node = rclpy.create_node('signal_observer', namespace=NAMESPACE)
        control_qos = QoSProfile(
            depth=1,
            reliability=QoSReliabilityPolicy.RELIABLE,
            durability=QoSDurabilityPolicy.VOLATILE,
        )
        self.vision = (
            self.node.create_publisher(String, 'vision', control_qos)
            if arm_allowed
            else None
        )
        self.operator = (
            self.node.create_publisher(String, 'operator', control_qos)
            if token
            else None
        )
        self.emergency = (
            self.node.create_publisher(Bool, 'emergency_stop', 10)
            if arm_allowed
            else None
        )
        self.camera_group = MutuallyExclusiveCallbackGroup()
        self.vision_group = MutuallyExclusiveCallbackGroup()
        self.node.create_subscription(
            CompressedImage,
            CAMERA,
            self.camera,
            LIVE_QOS,
            callback_group=self.camera_group,
        )
        if arm_allowed:
            self.node.create_subscription(
                String, 'status', self.receive_status, control_qos
            )
        self.node.create_timer(RESEND_S, self.publish_operator)
        self.vision_ready = self.node.create_guard_condition(
            self.publish_vision, self.vision_group
        )
        self.node.create_timer(
            RESEND_S, self.publish_vision, callback_group=self.vision_group
        )

    def camera(self, message, info):
        now = monotonic()
        gid = self.publisher_gid(CAMERA, info)
        if gid is None:
            return
        if self.camera_gid is not None and gid != self.camera_gid:
            self.session.stop('MULTIPLE_CAMERA_SOURCES')
            return
        if message.header.frame_id != ROBOT + '/front_optical_frame':
            self.session.stop('WRONG_CAMERA_FRAME')
            return
        timestamp = message.header.stamp
        stamp = timestamp.sec * 1_000_000_000 + timestamp.nanosec
        if stamp <= self.session.last_stamp or not 5 <= len(message.data) <= 2_000_000:
            return
        image = cv2.imdecode(
            np.frombuffer(message.data, dtype=np.uint8), cv2.IMREAD_COLOR
        )
        if image is None or image.shape != (HEIGHT, WIDTH, 3):
            return
        self.camera_gid = gid
        with self.session.condition:
            if self.session.finish.is_set():
                return
            self.session.last_stamp = stamp
            self.session.received += 1
            status_on_arrival = self.session.status[0] if self.session.status else None
            frame = (stamp, now, image, status_on_arrival)
            self.session.latest_camera = frame
            if self.session.recording_open(now):
                try:
                    self.session.frames.put_nowait(frame)
                except Full:
                    self.session.stop('RECORDER_QUEUE_FULL')
            self.session.condition.notify_all()

    def receive_status(self, message, info):
        received = monotonic()
        gid = self.publisher_gid(f'{NAMESPACE}/status', info)
        if gid is None:
            return
        if self.status_gid is not None and gid != self.status_gid:
            self.session.stop('MULTIPLE_STATUS_SOURCES')
            return
        try:
            status = json.loads(message.data)
            epoch = status['robot_epoch_ns']
            if type(epoch) is not int or epoch <= 0:
                return
            if not all(isinstance(status.get(key), str) for key in ('stage', 'reason')):
                return
            for key in (
                'speed_mps',
                'station_m',
                'stop_line_m',
                'target_remaining_m',
                'eta_s',
                'motor_work_s',
                'line_width_px',
                'requested_v_mps',
                'parking_error_m',
                'left_target_mps',
                'right_target_mps',
                'left_actual_mps',
                'right_actual_mps',
            ):
                value = status.get(key)
                if value is not None and (
                    type(value) not in (int, float) or not math.isfinite(value)
                ):
                    return
        except (KeyError, TypeError, ValueError):
            return
        with self.session.condition:
            old = self.session.status
            if old and epoch <= old[0]['robot_epoch_ns']:
                return
            self.status_gid = gid
            self.session.status = status, received
            if self.session.status_log:
                self.session.status_log.write(
                    json.dumps(status, allow_nan=False) + '\n'
                )
            if status['stage'] == 'WAITING_SENSORS':
                self.session.armed = False
            if status['stage'] == 'STOP':
                self.session.armed = False
                self.session.drive_closed = True
                if self.session.stop_reason == 'OBSERVER_EXIT':
                    self.session.stop_reason = status['reason']
                if self.session.record_until is None:
                    self.session.record_until = received + 1.6
        self.publish_operator()
        if status['stage'] == 'STOP' and (old is None or old[0]['stage'] != 'STOP'):
            print(f'Pinky stopped: {status["reason"]}', flush=True)

    def publisher_gid(self, topic, info):
        endpoints = self.node.get_publishers_info_by_topic(topic)
        if len(endpoints) > 1:
            self.session.stop(f'MULTIPLE_PUBLISHERS:{topic}')
        if len(endpoints) != 1:
            return None
        graph_gid = bytes(endpoints[0].endpoint_gid)
        if not any(graph_gid):
            return None
        # This Jazzy build only exposes timestamps in the callback metadata.
        received_gid = info.get('publisher_gid')
        if received_gid is not None and bytes(received_gid) != graph_gid:
            self.session.stop(f'UNEXPECTED_PUBLISHER:{topic}')
            return None
        return graph_gid

    def publish_vision(self):
        if self.vision is None:
            return
        now = monotonic()
        with self.session.condition:
            result = self.session.latest_result
            if (
                self.session.finish.is_set()
                or not result
                or now - result[1] > ACTIVE_AGE_S
            ):
                return
            stamp, _, data, _ = result
        # Send new inferences immediately. A timer retry carries the original
        # camera stamp so the robot counts it only once as green evidence.
        if (
            stamp == self.last_vision_stamp
            and now - self.last_vision_send < RESEND_S / 2
        ):
            return
        self.vision.publish(encoded(data['observation']))
        self.last_vision_stamp, self.last_vision_send = stamp, now

    def publish_operator(self):
        if self.operator is None:
            return
        now = monotonic()
        with self.session.condition:
            status = self.session.status
            confirm = bool(self.session.armed and self.session.healthy(now))
            if self.session.armed and not confirm:
                self.session.stop_reason = 'OPERATOR_LINK_OR_PROCESSING_TIMEOUT'
                self.session.armed = False
                self.session.drive_closed = True
                feeds = {
                    'camera': self.session.latest_camera,
                    'vision': self.session.latest_result,
                    'status': status,
                }
                ages = {
                    name: None if sample is None else round((now - sample[1]) * 1000)
                    for name, sample in feeds.items()
                }
                print(
                    f'Operator lease closed. Input ages in ms {ages}. '
                    f'GUI age {round((now - self.session.last_gui) * 1000)} ms.',
                    flush=True,
                )
            if not status or now - status[1] > ACTIVE_AGE_S:
                return
            echo = status[0]['robot_epoch_ns']
        # Fresh status gets an immediate echo. The timer retries if its first
        # reply was lost, without advancing the robot's original deadline.
        packet_key = (echo, confirm)
        if self.last_echo == packet_key and now - self.last_echo_send < RESEND_S / 2:
            return
        self.counter += 1
        packet = {
            'token': self.token,
            'counter': self.counter,
            'confirm': confirm,
            'echo_ns': echo,
        }
        self.operator.publish(encoded(packet))
        self.last_echo, self.last_echo_send = packet_key, now

    def halt(self):
        if self.emergency:
            for _ in range(3):
                self.emergency.publish(Bool(data=True))
                self.publish_operator()
                sleep(0.04)


def infer(session, perception, signal_vision_ready):
    previous = 0
    try:
        while not session.finish.is_set():
            with session.condition:
                session.condition.wait_for(
                    lambda previous=previous: session.finish.is_set()
                    or (
                        session.latest_camera is not None
                        and session.latest_camera[0] > previous
                    )
                )
                if session.finish.is_set():
                    return
                stamp, received, image, _ = session.latest_camera
            started = monotonic()
            result = perception.observe(image, stamp)
            result['inference_ms'] = round((monotonic() - started) * 1000, 2)
            with session.condition:
                current = (stamp, received, result, image)
                session.latest_result = current
                if session.recording_open(monotonic()) or not session.frames.empty():
                    session.results[stamp] = current
                session.inferred += 1
                session.accepted[stamp] = current
                while len(session.accepted) > 16:
                    del session.accepted[next(iter(session.accepted))]
                observation = result['observation']
                if (
                    observation['lane'].get('front_state') == 'CLEAR'
                    and observation['lines']
                    and observation['lamp_box'] is not None
                    and observation['signal'] != 'UNKNOWN'
                    and monotonic() - received <= ACTIVE_AGE_S
                ):
                    session.ready_stamps += 1
                else:
                    session.ready_stamps = 0
                session.condition.notify_all()
            signal_vision_ready()
            previous = stamp
    except Exception as error:
        session.inference_fault = f'{type(error).__name__}: {error}'
        session.stop('PERCEPTION_ERROR')


def number(value, units):
    return '--' if value is None else f'{value * 100:.1f} {units}'


def compose(image, result=None, status=None, fallback='OBSERVING'):
    result, status = result or {}, status or {}
    canvas = np.full(
        (HEIGHT + HEADER_HEIGHT, WIDTH * 2, 3), (24, 28, 35), dtype=np.uint8
    )
    canvas[HEADER_HEIGHT:, :WIDTH] = image
    right = canvas[HEADER_HEIGHT:, WIDTH:]
    right[:] = image
    obs = result.get('observation', {})
    signal = status.get('signal_state', obs.get('signal', 'UNKNOWN'))
    matched = not status or status.get('source_ns') == obs.get('source_ns')
    stopped = status.get('stage') == 'STOP'
    if stopped:
        signal = obs.get('signal', 'UNKNOWN')
    elif not matched:
        result = {}

    color = COLORS.get(signal, (170, 192, 210))
    box = result.get('lamp_box')
    if box:
        cv2.rectangle(right, tuple(box[:2]), tuple(box[2:]), color, 2, cv2.LINE_AA)
    lane = result.get('left_lane', {}).get('left_pixels', [])
    if len(lane) >= 2:
        cv2.polylines(
            right,
            [np.asarray(lane, dtype=np.int32)],
            False,
            (30, 235, 241),
            2,
            cv2.LINE_AA,
        )
    right_edge = result.get('left_lane', {}).get('right_pixels', [])
    if len(right_edge) >= 2:
        cv2.polylines(
            right, [np.asarray(right_edge, dtype=np.int32)], False, (234, 185, 50), 2
        )
    for sign in result.get('signs', ()):
        x, y, r, b = sign['box']
        cv2.rectangle(right, (x, y), (r, b), (243, 170, 80), 2)
        cv2.putText(
            right,
            str(sign['limit_kmh']),
            (x, y),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.55,
            (243, 170, 80),
            1,
        )
    for target in result.get('target_evidence', ()):
        if target.get('far_pixels') is not None:
            cv2.line(right, *target['pixels'], (91, 240, 164), 2, cv2.LINE_AA)
            cv2.line(right, *target['far_pixels'], (91, 240, 164), 2, cv2.LINE_AA)
            x, y = target['pixels'][0]
            cv2.putText(
                right,
                f'Cam {(target["distance_m"] - NOSE_M) * 100:.1f} cm',
                (max(4, min(x, WIDTH - 140)), max(18, y - 5)),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.48,
                (95, 255, 185),
                1,
                cv2.LINE_AA,
            )

    def label(text, x, y, tint=(227, 232, 242)):
        cv2.putText(
            canvas, text, (x, y), cv2.FONT_HERSHEY_SIMPLEX, 0.59, tint, 1, cv2.LINE_AA
        )

    label('RAW CAMERA', 12, 22)
    label('ANNOTATED', WIDTH + 12, 22)
    bumper_range = status.get('stop_line_m')
    if bumper_range is None:
        line_text = 'Gap --'
    else:
        line_text = f'Stop line from bumper {number(bumper_range, "cm")}'
    label(f'Lamp {signal}    {line_text}', 12, 45, color)
    label(
        f'Measured speed {number(status.get("speed_mps"), "cm/s")}    Travel {number(status.get("station_m"), "cm")}',
        WIDTH + 12,
        45,
    )
    stage = status.get('stage', fallback)
    reason = status.get('reason') or (result.get('left_lane') or {}).get('reason')
    label(f'Drive {stage}' + (f' / {reason}' if reason else ''), 12, 67)
    yaw = status.get('applied_w_rad_s')
    if yaw is not None:
        scan = 'clear' if status.get('scan_clear') else 'unavailable'
        label(f'Applied yaw {yaw:+.3f} rad/s    Scan {scan}', WIDTH + 12, 67)
    remaining = number(status.get('target_remaining_m'), 'cm')
    eta = status.get('eta_s')
    work = status.get('motor_work_s')
    width_px = status.get('line_width_px')
    width_text = '--' if width_px is None else f'{width_px:.1f} px'
    line_id = status.get('line_id') or '--'
    label(f'Line {line_id} remaining {remaining}    Width {width_text}', 12, 90)
    label(
        'ETA '
        + ('UNKNOWN' if eta is None else f'{eta:.2f} s')
        + '    Motor work '
        + ('--' if work is None else f'{work:.1f} s'),
        WIDTH + 12,
        90,
    )
    goal_speed = number(status.get('requested_v_mps'), 'cm/s')
    error = status.get('parking_error_m')
    error_text = '--' if error is None else f'{error * 100:+.2f} cm'
    label(f'Target speed {goal_speed}    Parking error {error_text}', 12, 112)
    label(f'Range source {status.get("range_source", "UNKNOWN")}', WIDTH + 12, 112)
    label(
        f'Left wheel target {number(status.get("left_target_mps"), "cm/s")}'
        f'    Actual {number(status.get("left_actual_mps"), "cm/s")}',
        12,
        134,
    )
    label(
        f'Right wheel target {number(status.get("right_target_mps"), "cm/s")}'
        f'    Actual {number(status.get("right_actual_mps"), "cm/s")}',
        WIDTH + 12,
        134,
    )
    fault = status.get('fault')
    if isinstance(fault, dict):
        label(
            f'{fault.get("file", "")} / {fault.get("function", "")}',
            12,
            155,
            (75, 120, 255),
        )
        label(str(fault.get('condition', ''))[:50], WIDTH + 12, 155, (75, 120, 255))
        if 'motor_id' in fault:
            label(
                f'Motor {fault["motor_id"]}  Goal {fault["actual_goal_raw"]}'
                f' / expected {fault["expected_goal_raw"]} raw',
                12,
                176,
            )
            label(
                f'Speed {fault["actual_wheel_speed_raw"]} raw'
                f' / range [{fault["min_wheel_speed_raw"]}, {fault["max_wheel_speed_raw"]}]',
                WIDTH + 12,
                176,
            )
        elif 'max_abs_velocity_raw' in fault:
            velocities = [m['velocity_raw'] for m in fault['motors']]
            label(
                f'Wheel speeds {velocities} raw / abs max {fault["max_abs_velocity_raw"]}',
                12,
                176,
            )
        elif (
            fault.get('scan_age_ms') is not None
            and fault.get('vision_age_ms') is not None
        ):
            label(
                f'Vision {fault["vision_age_ms"]:.0f}/{fault["vision_limit_ms"]:.0f} ms'
                f'    LiDAR {fault["scan_age_ms"]:.0f}/{fault["scan_limit_ms"]:.0f} ms',
                12,
                176,
            )
    display = obs if stopped else status
    lane = display.get('lane', obs.get('lane', {}))
    label(
        f'Left Y {number(lane.get("left_y_m"), "cm")}   Right Y {number(lane.get("right_y_m"), "cm")}   Limit {display.get("limit") or obs.get("limit", "--")}',
        12,
        199,
    )
    label(
        str(display.get('lamp_reason', obs.get('lamp_reason', '--'))), WIDTH + 12, 199
    )
    label(
        'PC preview'
        if not status
        else 'Live perception / final vehicle telemetry'
        if stopped
        else 'Vehicle / matched capture'
        if matched
        else 'Vehicle status / different capture',
        12,
        222,
    )
    label(
        'Q: close'
        if stopped or fallback == 'PREVIEW'
        else 'Space: arm    Esc: emergency stop    Q: close',
        WIDTH + 12,
        222,
    )
    return canvas


def record(session, out, fps):
    writer = None
    try:
        writer = cv2.VideoWriter(
            str(out / 'camera_and_perception.mp4'),
            cv2.VideoWriter_fourcc(*'mp4v'),
            fps,
            (WIDTH * 2, HEIGHT + HEADER_HEIGHT),
        )
        if not writer.isOpened():
            raise OSError('Cannot open MP4 recorder')
        with (out / 'frames.jsonl').open('x', buffering=1) as log:
            while session.recording_open(monotonic()) or not session.frames.empty():
                try:
                    stamp, received, image, status = session.frames.get(timeout=0.10)
                except Empty:
                    continue
                with session.condition:
                    session.condition.wait_for(
                        lambda stamp=stamp: session.finish.is_set()
                        or stamp in session.results,
                        timeout=max(0.0, received + RECORD_WAIT_S - monotonic()),
                    )
                    found = session.results.pop(stamp, None)
                    for expired in tuple(session.results):
                        if expired < stamp:
                            del session.results[expired]
                result = found[2] if found else None
                with session.condition:
                    accepted = (
                        session.accepted.get(status.get('source_ns'))
                        if status
                        else None
                    )
                canvas = compose(image, result, status)
                if accepted and status and status.get('stage') != 'STOP':
                    canvas = compose(accepted[3], accepted[2], status)
                    canvas[HEADER_HEIGHT:, :WIDTH] = image
                writer.write(canvas)
                session.recorded += 1
                log.write(
                    json.dumps(
                        {
                            'frame_index': session.recorded,
                            'video_seconds': (session.recorded - 1) / fps,
                            'source_ns': stamp,
                            'recorder_age_ms': round(
                                (monotonic() - received) * 1000, 2
                            ),
                            'vision': result,
                            'robot': status,
                        },
                        allow_nan=False,
                    )
                    + '\n'
                )
                session.frames.task_done()
    except (OSError, ValueError, TypeError, cv2.error) as error:
        print(f'Recorder failed: {error}', flush=True)
        session.stop('RECORDER_ERROR')
    finally:
        if writer is not None:
            writer.release()
            if session.record_until is not None and not session.finish.is_set():
                print(
                    f'Video finalized in {out}. Live preview remains open.', flush=True
                )


def gui(session, arm_allowed, remote):
    blank = np.full((HEIGHT, WIDTH, 3), (30, 32, 37), dtype=np.uint8)
    cv2.namedWindow(TITLE, cv2.WINDOW_NORMAL)
    cv2.resizeWindow(TITLE, WIDTH * 2, HEIGHT + HEADER_HEIGHT)
    while not session.finish.is_set():
        with session.condition:
            now = monotonic()
            session.last_gui = now
            camera, result, status = (
                session.latest_camera,
                session.latest_result,
                session.status,
            )
            state = 'PREVIEW' if not arm_allowed else 'WAITING_FOR_VEHICLE'
            if remote and remote.poll() is not None:
                state = 'VEHICLE_PROCESS_EXITED'
                session.drive_closed = True
                session.armed = False
            data = status[0] if status else {}
            fresh = bool(camera and now - camera[1] <= ACTIVE_AGE_S)
            if data and data['stage'] != 'STOP' and now - status[1] > ACTIVE_AGE_S:
                state = 'VEHICLE_STATUS_STALE'
                data = {}
            accepted = session.accepted.get(data.get('source_ns')) if data else result
            if data.get('stage') == 'STOP':
                accepted = result
            if not fresh:
                state = 'CAMERA_STALE'
        raw = camera[2] if camera else blank
        image, evidence = (accepted[3], accepted[2]) if accepted else (raw, None)
        canvas = compose(image, evidence, data, state)
        canvas[HEADER_HEIGHT:, :WIDTH] = raw
        if not fresh:
            cv2.putText(
                canvas,
                'CAMERA STALE',
                (15, HEADER_HEIGHT + 40),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.8,
                (0, 0, 255),
                2,
            )
        cv2.imshow(TITLE, canvas)
        key = cv2.waitKey(20) & 0xFF
        if key == 27 and arm_allowed:
            with session.condition:
                session.armed = False
                session.drive_closed = True
            session.halt()
        if (
            key in (ord('q'), ord('Q'))
            or cv2.getWindowProperty(TITLE, cv2.WND_PROP_VISIBLE) < 1
        ):
            session.stop('OPERATOR_EXIT')
            return
        if key == 32 and arm_allowed:
            with session.condition:
                if (
                    not session.drive_closed
                    and session.healthy(monotonic())
                    and session.ready_stamps >= 3
                    and data.get('stage') == 'READY_FOR_OPERATOR'
                    and data.get('scan_clear') is True
                ):
                    session.armed = True
                else:
                    print(
                        'Waiting for fresh lane, light, stop line and clear sensors.',
                        flush=True,
                    )


def spin(executor, session):
    try:
        while rclpy.ok() and not session.finish.is_set():
            executor.spin_once(timeout_sec=0.05)
    except Exception as error:
        print(f'ROS observer failed: {error}', flush=True)
        session.stop('ROS_OBSERVER_ERROR')


def run(args, perception, remote):
    args.out.mkdir(parents=True, exist_ok=False)
    cv2.setNumThreads(1)
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    session = Session()
    ros = SignalObserver(session, args.token, args.execute)
    session.halt = ros.halt
    session.status_log = (args.out / 'vehicle_status.jsonl').open('x', buffering=1)
    executor = MultiThreadedExecutor(num_threads=3)
    executor.add_node(ros.node)
    threads = (
        Thread(target=spin, args=(executor, session), name='ros-observer'),
        Thread(
            target=record, args=(session, args.out, args.video_fps), name='recorder'
        ),
        Thread(
            target=infer,
            args=(session, perception, ros.vision_ready.trigger),
            name='vision-inference',
        ),
    )
    started = monotonic()
    for thread in threads:
        thread.start()
    print(
        f'Observer ready on ROS domain {os.environ.get("ROS_DOMAIN_ID", "0")}. '
        f'Device {perception.device}.',
        flush=True,
    )
    try:
        gui(session, args.execute, remote)
    except KeyboardInterrupt:
        session.stop('KEYBOARD_INTERRUPT')
    finally:
        session.stop('OBSERVER_EXIT')
        if args.execute:
            try:
                ros.halt()
            except Exception as error:
                print(
                    f'Could not send the closing ROS emergency pulse: {error}',
                    flush=True,
                )
        threads[0].join()
        executor.shutdown()
        session.status_log.close()
        for thread in threads[1:]:
            thread.join()
        executor.remove_node(ros.node)
        ros.node.destroy_node()
        rclpy.try_shutdown()
        cv2.destroyAllWindows()
        duration = monotonic() - started
        (args.out / 'session.json').write_text(
            json.dumps(
                {
                    'stop_reason': session.stop_reason,
                    'camera_frames': session.received,
                    'recorded_frames': session.recorded,
                    'inferred_frames': session.inferred,
                    'processing_fps_wall': round(
                        session.inferred / max(duration, 0.001), 3
                    ),
                    'inference_fault': session.inference_fault,
                    'seconds': round(duration, 3),
                    'recording_nominal_fps': args.video_fps,
                    'lamp_roi': args.lamp_roi,
                    'camera_ahead_axle_m': CAMERA_X_M,
                },
                indent=2,
            )
            + '\n'
        )
        print(
            f'Saved {session.recorded} frames in {args.out}. Reason {session.stop_reason}.',
            flush=True,
        )
    if session.stop_reason in {
        'PERCEPTION_ERROR',
        'ROS_OBSERVER_ERROR',
        'RECORDER_ERROR',
    }:
        raise SystemExit(1)
