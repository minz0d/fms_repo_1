"""Exclusive guarded motor bus, encoder feedback, LiDAR and verified shutdown."""

import json
import math
import signal
from pathlib import Path
from time import monotonic, sleep

from settings import ACCEL_MPS2, MAX_SPEED_MPS, RAW_MPS, SCAN_TIMEOUT_S, TICK_M
from settings import CONTROL_S as POLL_S
from settings import NOSE_M as BASE_FRONT_M
from settings import TRACK_M as WHEEL_TRACK_M

UART = '/dev/ttyAMA4'
MOTORS = (1, 2)
WATCHDOG_TICKS = 12
GOAL = 104
TORQUE = 64
WATCHDOG = 98


def log(stage, **fields):
    print(
        json.dumps({'stage': stage, 'monotonic_s': monotonic(), **fields}), flush=True
    )


def interrupt(signum, frame):
    raise InterruptedError(f'Signal {signum}')


class MotorBus:
    def __init__(self, port, sdk):
        self.port, self.sdk = port, sdk
        self.last_goals = {}

    def read(self, motor, address, size=1):
        transaction = getattr(self.sdk, f'read{size}ByteTxRx')
        value, comm, error = transaction(self.port, motor, address)
        if comm != 0 or error != 0:
            raise RuntimeError(
                f'Read failed: motor={motor} address={address} {comm}/{error}'
            )
        return value

    def write(self, motor, address, value, size=1):
        permitted = {
            (GOAL, 4): (0,),
            (TORQUE, 1): (0, 1),
            (WATCHDOG, 1): (WATCHDOG_TICKS,),
        }
        if value not in permitted.get((address, size), ()):
            raise ValueError('This bench procedure allows only a zero motor target')
        self.write_checked(motor, address, value, size)

    def write_checked(self, motor, address, value, size):
        transaction = getattr(self.sdk, f'write{size}ByteTxRx')
        comm, error = transaction(self.port, motor, address, value)
        if address == GOAL:
            self.last_goals[motor] = {
                'address': address,
                'size': size,
                'value_raw': signed32(value),
                'comm': comm,
                'error': error,
                'monotonic_s': monotonic(),
            }
        if comm != 0 or error != 0:
            raise RuntimeError(
                f'Write failed: motor={motor} address={address} {comm}/{error}'
            )

    def state(self):
        return [
            {
                'id': motor,
                'torque': self.read(motor, TORQUE),
                'goal': self.read(motor, GOAL, 4),
                'watchdog': self.read(motor, WATCHDOG),
                'velocity_raw': signed32(self.read(motor, 128, 4)),
                'position': self.read(motor, 132, 4),
            }
            for motor in MOTORS
        ]


def signed32(value):
    return value - 2**32 if value >= 2**31 else value


def stationary(state, origin):
    return all(
        abs(item['velocity_raw']) <= 1
        and abs(signed32((item['position'] - start) % 2**32)) <= 2
        for item, start in zip(state, origin, strict=True)
    )


def require(state, **expected):
    if any(item[key] != value for item in state for key, value in expected.items()):
        raise RuntimeError(f'Readback does not match {expected}: {state}')


def check_config(bus):
    expected = {0: 1200, 6: 53, 10: 0, 11: 1, 60: 0, 64: 0, 68: 2, 69: 0, 70: 0}
    for motor in MOTORS:
        values = {
            addr: bus.read(motor, addr, 2 if addr == 0 else 1) for addr in expected
        }
        if values != expected or bus.read(motor, 44, 4) <= 0:
            raise RuntimeError(f'Unrecognized motor configuration: {motor} {values}')


UINT32 = 1 << 32
BASE_HALF_WIDTH_M = 0.060
SWEEP_HALF_WIDTH_M = BASE_HALF_WIDTH_M + 0.030
NOSE_CLEARANCE_M = 0.100
BRAKING_RESERVE_M = 0.013
START_SPAN_M = 0.022
ARM_CLEAR_SCANS = 3

MAX_YAW_RAD_S = 0.20
MAX_HEADING_RAD = 0.12
MAX_GOAL_RAW = int((MAX_SPEED_MPS + MAX_YAW_RAD_S * WHEEL_TRACK_M / 2) / RAW_MPS)
MAX_READ_RAW = MAX_GOAL_RAW + 8
MIN_READ_RAW = -2
CAMERA_TIMEOUT_S = 0.18


SETTLE_LIMIT_S = 0.38
SETTLE_PERIOD_S = 0.045


SIGNALS = {signal.SIGINT, signal.SIGTERM, signal.SIGHUP, signal.SIGALRM}


def front_clearance(scan):
    """Measure longitudinal distance beyond the front within the padded vehicle path."""
    result = {
        'clear': False,
        'forward_rays': 0,
        'nearest_xy_m': None,
        'nearest_body_m': None,
        'nearest_swept_body_m': None,
        'near_shell': False,
    }
    if scan.header.frame_id != 'rplidar_link' or not 8 <= len(scan.ranges) <= 14400:
        return result
    metadata = (scan.range_min, scan.range_max, scan.angle_min, scan.angle_increment)
    if not all(map(math.isfinite, metadata)) or not (
        0 < scan.range_min < scan.range_max and 0 < abs(scan.angle_increment) <= 0.1
    ):
        return result
    nearest = math.inf
    for idx, distance in enumerate(scan.ranges):
        angle = math.remainder(
            scan.angle_min + idx * scan.angle_increment + math.pi, math.tau
        )
        if not math.isfinite(distance) or abs(angle) >= math.pi / 2:
            continue
        x, y = -0.017 + distance * math.cos(angle), distance * math.sin(angle)
        if 0 < distance < scan.range_min and x >= 0 and abs(y) <= SWEEP_HALF_WIDTH_M:
            # Do not discard a chassis-like short ray in an occupied sector.
            result['near_shell'] = True
        if not scan.range_min <= distance <= scan.range_max:
            continue
        if abs(angle) <= math.radians(22):
            result['forward_rays'] += 1
        if x < 0 or abs(y) > SWEEP_HALF_WIDTH_M:
            continue
        if x < nearest:
            nearest = x
            result['nearest_xy_m'] = (x, y)
    if math.isfinite(nearest):
        result['nearest_body_m'] = nearest - BASE_FRONT_M
        result['nearest_swept_body_m'] = nearest - BASE_FRONT_M - START_SPAN_M
    result['clear'] = (
        result['forward_rays'] >= 8
        and result['nearest_body_m'] is not None
        and result['nearest_body_m'] > NOSE_CLEARANCE_M + BRAKING_RESERVE_M
        and not result['near_shell']
    )
    return result


class LaserGate:
    def __init__(self):
        self.last_stamp = None
        self.source_age = math.inf
        self.received = 0.0
        self.report = None
        self.clear_streak = 0
        self.arm_streak = 0

    def update(self, scan, ros_time, now):
        stamp = scan.header.stamp.sec + scan.header.stamp.nanosec / 1e9
        age = ros_time - stamp
        if not 0 <= age <= SCAN_TIMEOUT_S or (
            self.last_stamp is not None and stamp <= self.last_stamp
        ):
            self.report = None
            self.clear_streak = 0
            self.arm_streak = 0
            return
        if self.last_stamp is not None and stamp - self.last_stamp > SCAN_TIMEOUT_S:
            self.clear_streak = 0
            self.arm_streak = 0
        self.last_stamp, self.source_age, self.received = stamp, age, now
        self.report = front_clearance(scan)
        self.clear_streak = self.clear_streak + 1 if self.report['clear'] else 0
        self.arm_streak = (
            self.arm_streak + 1
            if (
                self.report['clear']
                and self.report['nearest_swept_body_m']
                > NOSE_CLEARANCE_M + BRAKING_RESERVE_M
            )
            else 0
        )

    def clear(self, now):
        return (
            self.report is not None
            and self.report['clear']
            and 0 <= now - self.received <= SCAN_TIMEOUT_S - self.source_age
        )

    def clear_for_start(self, now):
        return self.clear(now) and self.arm_streak >= ARM_CLEAR_SCANS


class LaneBus(MotorBus):
    def write(self, motor, address, value, size=1):
        if motor not in MOTORS:
            raise ValueError('Unrecognized wheel ID')
        sign = 1 if motor == 1 else -1
        permitted = (
            address == GOAL
            and size == 4
            and type(value) is int
            and 0 <= value < UINT32
            and 0 <= sign * signed32(value) <= MAX_GOAL_RAW
        ) or (address, size, value) == (WATCHDOG, 1, 0)
        if not permitted:
            return super().write(motor, address, value, size)
        self.write_checked(motor, address, value, size)


def read_command(line, previous):
    obj = json.loads(line)
    if not isinstance(obj, dict):
        raise ValueError('Expected a JSON command object')
    op, seq = obj.get('op'), obj.get('seq')
    if type(seq) is not int or not previous < seq <= 2**53 - 1:
        raise ValueError('Command sequence must strictly increase')
    if op == 'stop' and set(obj) == {'op', 'seq'}:
        return op, seq, 0.0, 0.0
    if op != 'drive' or set(obj) != {'op', 'seq', 'v_mps', 'w_rad_s'}:
        raise ValueError('Unknown command or fields')
    v, w = obj['v_mps'], obj['w_rad_s']
    if (
        type(v) not in (int, float)
        or type(w) not in (int, float)
        or not 0.0 <= v <= MAX_SPEED_MPS
        or not abs(w) <= min(MAX_YAW_RAD_S, 2 * v / WHEEL_TRACK_M) + 1e-9
    ):
        raise ValueError('Invalid speed, yaw rate, or reverse wheel command')
    return op, seq, float(v), float(w)


def raw_targets(v, w):
    half = w * WHEEL_TRACK_M / 2
    left, right = (max(0, int(s / RAW_MPS)) for s in (v - half, v + half))
    difference = int(MAX_YAW_RAD_S * WHEEL_TRACK_M / RAW_MPS)
    return min(left, right + difference), min(right, left + difference)


def distance(state, baseline):
    return tuple(
        signed32((row['position'] - beginning) % UINT32) * TICK_M * sign
        for row, beginning, sign in zip(state, baseline, (1, -1), strict=True)
    )


class ClosedLoop:
    def __init__(
        self, bus, laser, refresh, emit=log, *, course_m: float, deadline_s: float
    ):
        self.bus, self.laser, self.refresh = bus, laser, refresh
        self.emit = emit
        if not 0.30 <= course_m <= 10 or not 10 <= deadline_s <= 900:
            raise ValueError('Invalid supervised course bounds')
        self.course_m = course_m
        self.motion_limit_s = deadline_s
        self.quiet_count = 0
        self.wait_fault = None
        self.state = self.reference = self.origin = self.last_positions = None
        self.last_read = None
        self.watchdog = None
        self.ready = self.touched = False
        self.started = self.last_command = self.last_goals = None
        self.closed = False
        self.cadence = 0
        self.seq = -1
        self.raw = (0, 0)
        self.travel = (0.0, 0.0)
        self.max_travel = 0.0
        self.last_control = (0.0, 0.0)
        self.next_poll = 0.0
        self.motor_active_since = None
        self.motor_work_s = 0.0
        self.stop_verified = False
        self.fault_evidence = None
        self.settle_samples = 0
        self.settle_s = None

    def inspect(self):
        check_config(self.bus)
        if any(self.bus.read(m, 44, 4) != 445 for m in MOTORS):
            raise RuntimeError('Velocity limit differs from the inspected unit')
        first = self.bus.state()
        pair = tuple(item['watchdog'] for item in first)
        if pair not in ((0, 0), (WATCHDOG_TICKS,) * 2, (255, 255)):
            raise RuntimeError('Unknown or mixed previous watchdog state')
        self.watchdog = pair[0]
        require(first, torque=0, watchdog=self.watchdog)
        reference = [row['position'] for row in first]
        sleep(0.06)
        self.state = self.bus.state()
        require(self.state, torque=0, watchdog=self.watchdog)
        quiet_deadline = monotonic() + 1.0
        while not stationary(first, reference) or not stationary(self.state, reference):
            if monotonic() >= quiet_deadline:
                raise RuntimeError('Wheels were moving during initial readback')
            first = self.state
            reference = [row['position'] for row in first]
            sleep(0.06)
            self.state = self.bus.state()
            require(self.state, torque=0, watchdog=self.watchdog)
        if self.watchdog == 0:
            self.configure_cold_watchdog(first, reference)
        else:
            require(first, goal=0)
            require(self.state, goal=0)
        self.reference = [row['position'] for row in self.state]

    def configure_cold_watchdog(self, first, reference):
        goals = [row['goal'] for row in self.state]
        if goals != [row['goal'] for row in first]:
            raise RuntimeError(
                'Wheel goals changed during stationary cold-start checks'
            )
        # The verified Drive Mode disables torque-on-goal. Clear stale goals
        # before enabling this RAM-only watchdog or ever energizing the wheels.
        for motor, previous in zip(MOTORS, goals, strict=True):
            if previous:
                self.bus.write(motor, GOAL, 0, 4)
        zero = self.bus.state()
        require(zero, torque=0, goal=0, watchdog=0)
        if not stationary(zero, reference):
            raise RuntimeError(
                'Wheel position changed while zeroing cold-start targets'
            )
        for motor in MOTORS:
            self.bus.write(motor, WATCHDOG, WATCHDOG_TICKS)
        self.state = self.bus.state()
        require(self.state, torque=0, goal=0, watchdog=WATCHDOG_TICKS)
        if not stationary(self.state, reference):
            raise RuntimeError(
                'Wheel position changed during cold-start watchdog configuration'
            )
        self.watchdog = WATCHDOG_TICKS
        self.emit(
            'COLD_WATCHDOG_CONFIGURED',
            previous_goals_raw=goals,
            watchdog_ticks=WATCHDOG_TICKS,
            motors=self.state,
        )

    def scan_ok(self, targets=(0, 0), *, start=False):
        self.refresh()
        now = monotonic()
        if not self.laser.clear(now) or start and not self.laser.clear_for_start(now):
            return False
        extra = START_SPAN_M if start else 0.0
        return (
            self.laser.report['nearest_body_m']
            > self.clearance_minimum(targets) + extra
        )

    def clearance_minimum(self, targets=(0, 0)):
        measured = max((abs(row['velocity_raw']) for row in self.state), default=0)
        peak_raw = max(measured, max(self.raw), max(targets))
        # Preserve the confirmed probe's 13 mm minimum. At faster speeds
        # reserve travel over the last possible scan age, watchdog and poll.
        reserve = max(
            BRAKING_RESERVE_M, peak_raw * RAW_MPS * (SCAN_TIMEOUT_S + 0.24 + POLL_S)
        )
        return NOSE_CLEARANCE_M + reserve

    def fresh_command(self, now):
        return (
            self.last_command is not None
            and 0 <= now - self.last_command < CAMERA_TIMEOUT_S
        )

    def start(self, targets):
        self.state = self.bus.state()
        require(self.state, torque=0, goal=0, watchdog=self.watchdog)
        if any(abs(row['velocity_raw']) > 1 for row in self.state):
            raise RuntimeError('Wheels moved before startup')
        if not self.scan_ok(targets, start=True) or not self.fresh_command(monotonic()):
            raise RuntimeError('Clearance or host evidence was lost before arming')
        self.touched = True
        if self.watchdog == 255:
            for motor in MOTORS:
                self.bus.write(motor, WATCHDOG, 0)
            require(self.bus.state(), torque=0, goal=0, watchdog=0)
            for motor in MOTORS:
                self.bus.write(motor, WATCHDOG, WATCHDOG_TICKS)
        off = self.bus.state()
        require(off, torque=0, goal=0, watchdog=WATCHDOG_TICKS)
        self.origin = [row['position'] for row in off]
        if not self.scan_ok(targets, start=True) or not self.fresh_command(monotonic()):
            raise RuntimeError('Clearance became stale before torque enable')
        for motor in MOTORS:
            self.bus.write(motor, TORQUE, 1)
        self.state = self.bus.state()
        require(self.state, torque=1, goal=0, watchdog=WATCHDOG_TICKS)
        if not stationary(self.state, self.origin):
            raise RuntimeError('Wheel moved with zero goal before starting')
        if not self.scan_ok(targets, start=True) or not self.fresh_command(monotonic()):
            raise RuntimeError('Clearance became stale before first target')
        self.started = monotonic()
        self.last_goals = self.started - POLL_S
        self.last_positions = [row['position'] for row in self.state]
        self.last_read = self.started
        backup_deadline = self.motion_limit_s
        signal.setitimer(signal.ITIMER_REAL, backup_deadline)
        self.emit('MOTION', seq=self.seq)

    def apply(self, targets, v, w, now):
        increment = max(1, int(ACCEL_MPS2 * min(0.10, now - self.last_goals) / RAW_MPS))
        next_raw = tuple(
            min(wanted, old + increment)
            for wanted, old in zip(targets, self.raw, strict=True)
        )
        if next_raw != self.raw:
            for motor, goal, sign in zip(MOTORS, next_raw, (1, -1), strict=True):
                self.bus.write(motor, GOAL, (sign * goal) % UINT32, 4)
        self.raw, self.last_goals, self.last_control = next_raw, now, (v, w)

        updated = monotonic()
        if any(self.raw):
            if self.motor_active_since is None:
                self.motor_active_since = updated
        else:
            self.end_motor_work(updated)

    def end_motor_work(self, now):
        if self.motor_active_since is not None:
            self.motor_work_s += now - self.motor_active_since
            self.motor_active_since = None

    def work_time(self, now):
        active = (
            0.0 if self.motor_active_since is None else now - self.motor_active_since
        )
        return self.motor_work_s + active

    def command(self, line, now):
        if self.closed:
            return 'RUN_ALREADY_CLOSED'
        op, self.seq, v, w = read_command(line, self.seq)
        if op == 'stop':
            return 'OPERATOR_STOP'
        if v == 0:
            self.cadence = 0
            if self.started is None:
                return None
            if not self.fresh_command(now):
                return 'LOCAL_CONTROL_TIMEOUT'
            if not self.scan_ok():
                return 'INDEPENDENT_SCAN_CLEARANCE_LOST'
            self.last_command = now
            self.apply((0, 0), v, w, monotonic())
            return self.motion_deadline(monotonic())
        if v > MAX_SPEED_MPS + 1e-9:
            return 'REQUESTED_SPEED_CAP'
        if not self.ready:
            return 'INDEPENDENT_SCAN_NOT_READY'
        period = math.inf if self.last_command is None else now - self.last_command
        if period < 0.015:
            return None  # A queued burst cannot renew the camera lease.
        if self.started is not None and period >= CAMERA_TIMEOUT_S:
            return 'CAMERA_COMMAND_TIMEOUT'
        targets = raw_targets(v, w)
        if not self.scan_ok(targets, start=self.started is None):
            return 'INDEPENDENT_SCAN_CLEARANCE_LOST'
        self.cadence = self.cadence + 1 if period <= 0.12 else 1
        self.last_command = now
        if self.started is None:
            if self.cadence < 3:
                return None
            self.start(targets)
        if reason := self.motion_deadline(monotonic()):
            return reason
        self.apply(targets, v, w, monotonic())
        return None

    def motion_deadline(self, now):
        if self.started is None or now - self.started < self.motion_limit_s:
            return None
        return 'MOTION_TIMEOUT'

    def poll(self, now):
        if self.started is not None:
            if not self.fresh_command(now):
                return 'CAMERA_COMMAND_TIMEOUT'
            if not self.scan_ok():
                return 'INDEPENDENT_SCAN_CLEARANCE_LOST'
            if reason := self.motion_deadline(now):
                return reason
        if now < self.next_poll:
            return None
        self.state = self.bus.state()
        self.next_poll = now + POLL_S
        if self.started is None:
            require(self.state, torque=0, goal=0, watchdog=self.watchdog)
            if stationary(self.state, self.reference):
                self.quiet_count += 1
                if self.quiet_count >= 3:
                    self.wait_fault = None
            else:
                self.quiet_count = 0
                self.ready = False
                self.cadence = 0
                self.wait_fault = dict(
                    file=Path(__file__).name,
                    function='ClosedLoop.poll',
                    condition='WAIT_FOR_STILL_WHEELS',
                    motors=self.state,
                    reference=self.reference,
                    max_abs_velocity_raw=1,
                    max_position_delta_ticks=2,
                )
                self.reference = [row['position'] for row in self.state]
                self.emit('PREARM_WAIT', fault=self.wait_fault)
        else:
            if fault := self.motion_fault(monotonic()):
                return fault
        return None

    def motion_fault(self, now):
        require(self.state, torque=1, watchdog=WATCHDOG_TICKS)
        for item, target, sign in zip(self.state, self.raw, (1, -1), strict=True):
            expected = sign * target
            read_goal = signed32(item['goal'])
            speed_raw = sign * item['velocity_raw']
            if read_goal != expected or not MIN_READ_RAW <= speed_raw <= MAX_READ_RAW:
                self.fault_evidence = {
                    'file': Path(__file__).name,
                    'function': 'ClosedLoop.motion_fault',
                    'condition': (
                        'GOAL_READBACK_MISMATCH'
                        if read_goal != expected
                        else 'ACTUAL_WHEEL_SPEED_OUT_OF_BOUNDS'
                    ),
                    'motor_id': item['id'],
                    'motion_sign': sign,
                    'expected_goal_raw': expected,
                    'actual_goal_raw': read_goal,
                    'actual_wheel_speed_raw': speed_raw,
                    'actual_wheel_speed_mps': speed_raw * RAW_MPS,
                    'min_wheel_speed_raw': MIN_READ_RAW,
                    'max_wheel_speed_raw': MAX_READ_RAW,
                    'raw_mps': RAW_MPS,
                    'tick_m': TICK_M,
                    'motors': self.state,
                    'last_uart_goal_writes': dict(getattr(self.bus, 'last_goals', {})),
                }
                return 'MOTOR_GOAL_OR_VELOCITY_INVALID'
        dt = now - self.last_read
        delta = distance(self.state, self.last_positions)
        if not 0.0 < dt <= 0.15 or any(
            not -0.003 <= m <= 0.09 * dt + 0.002 for m in delta
        ):
            return 'ENCODER_TIMING_JUMP_OR_REVERSE'
        self.last_positions = [row['position'] for row in self.state]
        self.last_read = now
        self.travel = distance(self.state, self.origin)
        left, right = self.travel
        self.max_travel = max(self.max_travel, left, right)
        if (
            min(left, right) < -0.004
            or abs((right - left) / WHEEL_TRACK_M) > MAX_HEADING_RAD
        ):
            return 'WHEEL_DIRECTION_OR_HEADING_LIMIT'
        return 'COURSE_BOUNDARY' if self.max_travel + 0.035 >= self.course_m else None

    def finish(self, reason):
        if self.closed:
            return
        self.end_motor_work(monotonic())
        self.closed = True
        motion_elapsed_s = 0.0 if self.started is None else monotonic() - self.started
        mask = signal.pthread_sigmask(signal.SIG_BLOCK, SIGNALS)
        try:
            signal.setitimer(signal.ITIMER_REAL, 0)
            before_stop = self.travel
            if self.touched:
                self.disable()
                self.stop_verified = True
                if self.max_travel > self.course_m:
                    raise RuntimeError(
                        f'Measured post-stop travel exceeded {self.course_m} m: {self.travel}'
                    )
            else:
                require(self.state, torque=0, goal=0)
                self.stop_verified = True
            self.emit(
                'STOP',
                reason=reason,
                motors=self.state,
                travel_m=self.travel,
                motion_elapsed_s=motion_elapsed_s,
                coast_from_last_drive_sample_m=tuple(
                    a - b for a, b in zip(self.travel, before_stop, strict=True)
                ),
                settle_samples=self.settle_samples,
                settled_readbacks=2 if self.touched else 0,
                settle_s=self.settle_s,
                started=self.started is not None,
                torque_off_verified=True,
            )
        finally:
            signal.pthread_sigmask(signal.SIG_SETMASK, mask)

    def disable(self):
        errors = {}
        for motor in MOTORS:
            try:
                self.bus.write(motor, TORQUE, 0)
            except Exception as exc:
                errors[motor] = str(exc)
        for motor in tuple(errors):
            try:
                self.bus.write(motor, TORQUE, 0)
            except Exception as exc:
                errors[motor] += f'; retry: {exc}'
            else:
                del errors[motor]
        if errors:
            # End bus traffic so the hardware watchdog can expire.
            raise RuntimeError(f'Unknown torque-off state, use local cutoff: {errors}')
        self.state = self.bus.state()
        require(self.state, torque=0)
        for row in self.state:
            if row['goal'] and row['watchdog'] != 255:
                self.bus.write(row['id'], GOAL, 0, 4)
        self.wait_settled()

    def wait_settled(self):
        """After motor writes end, verify a stable, unpowered pair before a deadline."""
        started = monotonic()
        deadline = started + SETTLE_LIMIT_S
        previous = None
        mask = signal.pthread_sigmask(signal.SIG_UNBLOCK, {signal.SIGALRM})
        try:
            signal.setitimer(signal.ITIMER_REAL, SETTLE_LIMIT_S)
            while monotonic() < deadline:
                self.state = self.bus.state()
                self.settle_samples += 1
                if self.origin is not None:
                    self.travel = distance(self.state, self.origin)
                    self.max_travel = max(self.max_travel, *self.travel)
                require(self.state, torque=0)
                if any(row['goal'] and row['watchdog'] != 255 for row in self.state):
                    raise RuntimeError(
                        'Unlocked zero motor target could not be verified'
                    )
                now = monotonic()
                self.settle_s = now - started
                positions = tuple(row['position'] for row in self.state)
                quiet = all(abs(row['velocity_raw']) <= 2 for row in self.state)
                if quiet and positions == previous and now <= deadline:
                    return
                previous = positions if quiet else None
                sleep(max(0.0, min(SETTLE_PERIOD_S, deadline - now)))
        except InterruptedError as exc:
            raise RuntimeError('Wheel settle readback exceeded 0.38 s') from exc
        finally:
            signal.setitimer(signal.ITIMER_REAL, 0)
            signal.pthread_sigmask(signal.SIG_SETMASK, mask)
        raise RuntimeError('Wheels did not settle before the 0.38 s readback deadline')


class StopTrial(Exception):
    """An ordinary latched stop condition, distinct from a motor I/O fault."""


def publisher_name(endpoint):
    return f'{endpoint.node_namespace.rstrip("/")}/{endpoint.node_name}'
