"""Vehicle-side ROS adapter. Invoked only by the supervised SSH launcher."""

import fcntl
import json
import math
import select
import signal
import subprocess
import sys
import termios
from collections import deque
from contextlib import ExitStack
from pathlib import Path
from time import monotonic, sleep, time_ns

import ground_lane_drive_ros as guard
from inputs import TrialInputs, capture_station
from live_drive_guidance import Guidance
from policy import Policy
from sensor_launch_support import (
    VELOCITY_TOPICS,
    missing_accessories,
    sensor_graph,
    stop_accessory,
)
from settings import (
    CAMERA,
    CONTROL_S,
    FRAME,
    GAP_M,
    MAX_AGE_NS,
    NS,
    OPERATOR_NS,
    RAW_MPS,
    ROBOT,
    SCAN,
    STILL_MPS,
    TOLERANCE_M,
    TRACK_M,
    WARMUP_S,
)


def operator_closed() -> bool:
    return bool(select.select([sys.stdin], [], [], 0)[0])


def wheel_feedback(controller) -> tuple[float, float, float]:
    left, right = controller.travel
    v = (
        (controller.state[0]['velocity_raw'] - controller.state[1]['velocity_raw'])
        * RAW_MPS
        / 2
    )
    return (left + right) / 2, v, (right - left) / TRACK_M


def telemetry(controller, decision, obs, issue=None) -> dict:
    station, speed, _ = wheel_feedback(controller)
    gap = decision.gap_m if decision else None
    remaining = None if gap is None else max(0.0, gap - GAP_M)
    target = controller.raw if not controller.closed else (0, 0)
    return dict(
        station_m=station,
        speed_mps=speed,
        motor_work_s=controller.work_time(monotonic()),
        left_wheel_m=controller.travel[0],
        right_wheel_m=controller.travel[1],
        left_target_mps=target[0] * RAW_MPS,
        right_target_mps=target[1] * RAW_MPS,
        left_actual_mps=controller.state[0]['velocity_raw'] * RAW_MPS,
        right_actual_mps=-controller.state[1]['velocity_raw'] * RAW_MPS,
        applied_v_mps=sum(target) * RAW_MPS / 2,
        applied_w_rad_s=(target[1] - target[0]) * RAW_MPS / TRACK_M,
        stop_line_m=gap,
        line_id=decision.line_id if decision else None,
        range_source=decision.source if decision else 'UNKNOWN',
        line_width_px=decision.width_px if decision else None,
        target_remaining_m=remaining,
        eta_s=remaining / speed
        if remaining is not None and speed > STILL_MPS
        else None,
        source_ns=obs.source_ns if obs else None,
        signal_state=obs.signal if obs else 'UNKNOWN',
        lamp_reason=obs.lamp_reason if obs else 'WAIT_CAMERA',
        limit=obs.limit if obs else None,
        lane=obs.lane if obs else {},
        fault=issue,
    )


def drive(node, port, packet, params, journal):
    import rclpy
    from nav_msgs.msg import Odometry
    from rclpy.qos import QoSProfile, qos_profile_sensor_data
    from sensor_msgs.msg import CompressedImage, LaserScan
    from std_msgs.msg import Bool, String

    inputs = TrialInputs(params['token'])
    laser = guard.LaserGate()
    policy = Policy()
    guidance = Guidance()
    qos = QoSProfile(depth=1)
    status = node.create_publisher(String, NS + '/status', qos)
    odom = node.create_publisher(Odometry, NS + '/odom', qos_profile_sensor_data)
    endpoints = {}

    def log(stage, **fields):
        journal.write(
            json.dumps(
                dict(stage=stage, robot_epoch_ns=time_ns(), **fields), allow_nan=False
            )
            + '\n'
        )

    def verify(topic):
        kind, name = endpoints[topic]
        return inputs.verify_owner(
            topic, node.get_publishers_info_by_topic(topic), kind, name
        )

    def subscribe(topic, kind, datatype, callback, profile, observer=None):
        endpoints[topic] = (datatype, observer)

        def receive(msg, info):
            if (topic in inputs.owners or verify(topic)) and inputs.match(topic, info):
                callback(msg)

        node.create_subscription(kind, topic, receive, profile)

    def camera(msg):
        if msg.header.frame_id != ROBOT + '/front_optical_frame':
            inputs.trip('WRONG_CAMERA_FRAME')
        inputs.accept_camera(msg, time_ns())

    def refresh():
        if operator_closed():
            raise guard.StopTrial('CONSOLE_DISCONNECTED')
        rclpy.spin_once(node, timeout_sec=0.0)
        inputs.safety(time_ns())

    def graph_ready():
        if any(node.count_publishers(t) for t in VELOCITY_TOPICS):
            raise guard.StopTrial('EXTERNAL_DRIVE_PUBLISHER')
        return all(verify(t) for t in endpoints)

    def publish(stage, reason, **fields):
        epoch = time_ns()
        inputs.add_status(epoch)
        row = dict(
            stage=stage,
            reason=reason,
            robot_epoch_ns=epoch,
            operator_confirmed=inputs.confirmed,
            **fields,
        )
        status.publish(String(data=json.dumps(row, allow_nan=False)))
        row['drive_state'] = row.pop('stage')
        journal.write(json.dumps(dict(stage='CONTROL', **row), allow_nan=False) + '\n')

    controller = guard.ClosedLoop(
        guard.LaneBus(port, packet),
        laser,
        refresh,
        log,
        course_m=params['course_m'],
        deadline_s=params['timeout_s'],
    )
    observer = NS + '/signal_observer'
    subscribe(
        CAMERA,
        CompressedImage,
        'sensor_msgs/msg/CompressedImage',
        camera,
        qos_profile_sensor_data,
    )
    subscribe(
        SCAN,
        LaserScan,
        'sensor_msgs/msg/LaserScan',
        lambda msg: laser.update(msg, time_ns() / 1e9, monotonic()),
        qos_profile_sensor_data,
    )
    subscribe(
        NS + '/vision',
        String,
        'std_msgs/msg/String',
        lambda msg: inputs.accept_vision(json.loads(msg.data), time_ns()),
        qos,
        observer,
    )
    subscribe(
        NS + '/operator',
        String,
        'std_msgs/msg/String',
        lambda msg: inputs.accept_operator(
            json.loads(msg.data), time_ns(), controller.ready
        ),
        qos,
        observer,
    )
    node.create_subscription(
        Bool,
        NS + '/emergency_stop',
        lambda msg: inputs.trip('EMERGENCY_STOP') if msg.data else None,
        10,
    )
    history = deque(maxlen=32)
    begin = next_tick = monotonic()
    clear_since = None
    reason = 'SESSION_TIMEOUT'
    fault = decision = obs = None
    parked = 0
    sequence = 0
    x = y = last_station = last_yaw = 0.0
    try:
        controller.inspect()
        while monotonic() - begin < params['timeout_s']:
            refresh()
            now = monotonic()
            if now < next_tick:
                sleep(0.002)
                continue
            next_tick = now + CONTROL_S
            graph = graph_ready()
            inputs.safety(time_ns())
            if stop := controller.poll(now):
                raise guard.StopTrial(stop)
            stamp = time_ns()
            station, speed, yaw = wheel_feedback(controller)
            history.append((stamp, max(0.0, station)))
            x += (station - last_station) * math.cos((last_yaw + yaw) / 2)
            y += (station - last_station) * math.sin((last_yaw + yaw) / 2)
            last_station, last_yaw = station, yaw
            msg = Odometry()
            msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(stamp, 10**9)
            msg.header.frame_id, msg.child_frame_id = ROBOT + '/odom', FRAME
            msg.pose.pose.position.x, msg.pose.pose.position.y = x, y
            msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = (
                math.sin(yaw / 2),
                math.cos(yaw / 2),
            )
            msg.twist.twist.linear.x = speed
            msg.twist.twist.angular.z = (
                -sum(r['velocity_raw'] for r in controller.state) * RAW_MPS / TRACK_M
            )
            odom.publish(msg)
            obs = inputs.vision
            scan_ok = laser.clear(monotonic())
            v = w = 0.0
            if controller.started is None:
                clear = (
                    graph
                    and inputs.fresh_vision(stamp)
                    and controller.quiet_count >= 3
                    and laser.clear_for_start(monotonic())
                    and laser.report['nearest_swept_body_m']
                    > controller.clearance_minimum()
                )
                clear_since = (clear_since or now) if clear else None
                controller.ready = bool(clear and now - clear_since >= WARMUP_S)
                if not controller.ready:
                    controller.cadence = 0
                    policy = Policy()
                    decision = None
                    if inputs.confirmed:
                        inputs.confirmed = False
                        inputs.sent.clear()
                        guidance = Guidance()
                        log('PREARM_RESET', reason='PREARM_EVIDENCE_LOST')
            if not inputs.confirmed:
                stage = 'READY_FOR_OPERATOR' if controller.ready else 'WAITING_SENSORS'
                why = (
                    'SPACE_TO_ARM'
                    if controller.ready
                    else 'WAIT_WHEELS'
                    if controller.quiet_count < 3
                    else 'WAIT_ROS'
                    if not graph
                    else 'WAIT_VISION'
                    if not inputs.fresh_vision(stamp)
                    else 'WAIT_CLEAR_SCAN'
                    if not clear
                    else 'SCAN_WARMUP'
                )
            else:
                if not graph or not scan_ok:
                    raise guard.StopTrial('CONTROL_GRAPH_OR_SCAN_LOST')
                lane_v, turn, issue = guidance.step(
                    now,
                    obs.lane,
                    now - (stamp - obs.source_ns) / 1e9,
                    speed,
                    station,
                    yaw,
                    None,
                    obs.limit,
                )
                decision = policy.step(
                    obs,
                    now_s=now,
                    station=station,
                    speed=speed,
                    lane_v=lane_v,
                    lane_issue=issue,
                    capture_m=capture_station(history, obs.source_ns),
                )
                if decision.terminal:
                    reason = decision.reason
                    break
                stage, why = decision.state, decision.reason
                v = decision.v_mps
                if v > 0:
                    w = max(-2 * v / TRACK_M, min(2 * v / TRACK_M, turn * v / lane_v))
                else:
                    guidance.command_v = 0.0
                sequence += 1
                stop = controller.command(
                    json.dumps(dict(op='drive', seq=sequence, v_mps=v, w_rad_s=w)),
                    monotonic(),
                )
                if stop:
                    raise guard.StopTrial(stop)
            data = telemetry(controller, decision, obs, controller.wait_fault)
            if (
                stage == 'WAIT_GREEN'
                and abs(speed) <= STILL_MPS
                and decision.gap_m is not None
            ):
                parked += 1
                data['parking_error_m'] = decision.gap_m - GAP_M
                if parked == 3:
                    log('FIRST_RED_PARKED', **data)
            else:
                parked = 0
            publish(
                stage,
                why,
                requested_v_mps=v,
                requested_w_rad_s=w,
                scan_clear=scan_ok,
                line_stations_m=[policy.first.world, policy.second.world],
                **data,
            )
    except Exception as exc:
        reason = (
            str(exc)
            if isinstance(exc, guard.StopTrial)
            else f'{type(exc).__name__}: {exc}'
        )
        trace = exc.__traceback__
        while trace.tb_next:
            trace = trace.tb_next
        code = trace.tb_frame.f_code
        fault = controller.fault_evidence or dict(
            file=Path(code.co_filename).name,
            function=code.co_name,
            line=trace.tb_lineno,
            condition=reason,
            motors=controller.state,
            scan=laser.report,
            vision_age_ms=(time_ns() - obs.source_ns) / 1e6 if obs else None,
            vision_limit_ms=MAX_AGE_NS / 1e6,
            scan_age_ms=(time_ns() / 1e9 - laser.last_stamp) * 1e3
            if laser.last_stamp
            else None,
            scan_limit_ms=guard.SCAN_TIMEOUT_S * 1e3,
            operator_timeout_ms=OPERATOR_NS / 1e6,
        )
    finally:
        before = sum(controller.travel) / 2
        if controller.touched or controller.state:
            try:
                controller.finish(reason)
            except Exception as exc:
                fault = dict(
                    file='ground_lane_drive_ros.py',
                    function='ClosedLoop.finish',
                    condition=str(exc),
                    previous_fault=fault,
                    motors=controller.state,
                    original_reason=reason,
                )
                reason = 'STOP_VERIFICATION_FAILED'
                print(f'{reason}: {exc}', file=sys.stderr, flush=True)
    if fault:
        log('FAULT_EVIDENCE', reason=reason, fault=fault)
    if not controller.state:
        publish('STOP', reason, fault=fault, torque_off=False)
        raise RuntimeError(reason)
    data = telemetry(controller, decision, obs, fault)
    if controller.started is not None and controller.stop_verified:
        data['start_to_settled_s'] = monotonic() - controller.started
    if data['stop_line_m'] is not None:
        data['stop_line_m'] -= data['station_m'] - before
        data['target_remaining_m'] = max(0.0, data['stop_line_m'] - GAP_M)
        data['eta_s'] = None
    if reason == 'SECOND_LINE_STOP':
        error = data['stop_line_m'] - GAP_M
        data.update(
            parking_error_m=error,
            arrived=controller.stop_verified and abs(error) <= TOLERANCE_M,
        )
        if not data['arrived']:
            reason = 'OUTSIDE_TOLERANCE'
    for _ in range(5):
        publish(
            'STOP',
            reason,
            requested_v_mps=0.0,
            requested_w_rad_s=0.0,
            torque_off=controller.stop_verified,
            **data,
        )
        sleep(0.05)


def serve():
    import rclpy
    from dynamixel_sdk import PacketHandler, PortHandler
    from rclpy.signals import SignalHandlerOptions
    from settings import fingerprint

    params = json.loads(sys.stdin.readline())
    if (
        params['version'] != fingerprint()
        or len(params['token']) != 64
        or params['execute'] is not True
    ):
        raise ValueError('Invalid startup handshake or different source revisions')
    for sig in guard.SIGNALS:
        signal.signal(sig, guard.interrupt)
    folder = Path.home() / 'amode_pinky_pro' / 'runs' / str(time_ns())
    folder.mkdir(parents=True)
    print(folder, flush=True)
    with ExitStack() as owned:
        lock = owned.enter_context((Path.home() / '.amode-signal-trial.lock').open('a'))
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        sensors = owned.enter_context((folder / 'sensors.log').open('w'))
        for command, cwd in missing_accessories(sensor_graph()):
            child = subprocess.Popen(
                command,
                cwd=cwd,
                start_new_session=True,
                stdin=subprocess.DEVNULL,
                stdout=sensors,
                stderr=subprocess.STDOUT,
            )
            owned.callback(stop_accessory, child)
        if not sensor_graph(timeout_s=10.0)['ready']:
            raise RuntimeError('Camera/LiDAR failed to start')
        with ExitStack() as runtime:
            rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
            runtime.callback(rclpy.try_shutdown)
            node = rclpy.create_node('signal_base', namespace=NS)
            runtime.callback(node.destroy_node)
            owner = subprocess.run(
                ['fuser', guard.UART], capture_output=True, timeout=2
            )
            if owner.returncode != 1 or owner.stdout or owner.stderr:
                raise RuntimeError('Exclusive UART unavailable')
            port = PortHandler(guard.UART)
            if not port.openPort():
                raise RuntimeError('Motor UART failed')
            runtime.callback(port.closePort)
            if not port.setBaudRate(1_000_000):
                raise RuntimeError('Baud rate failed')
            fcntl.ioctl(port.ser.fileno(), termios.TIOCEXCL)
            port.ser.write_timeout = 0.025
            journal = runtime.enter_context(
                (folder / 'control.jsonl').open('x', buffering=1)
            )
            drive(node, port, PacketHandler(2.0), params, journal)
        # The preview stays available until the operator closes the GUI.
        sys.stdin.read(1)
