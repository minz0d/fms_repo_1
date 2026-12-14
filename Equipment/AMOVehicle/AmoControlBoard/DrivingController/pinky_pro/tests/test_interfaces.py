"""Pure data and CLI checks. No transport initialization or device I/O."""

import json
from dataclasses import asdict
from types import SimpleNamespace

import pytest
from autodrive import parse
from contract import Observation
from ground_lane_drive_ros import (
    WATCHDOG_TICKS,
    ClosedLoop,
    StopTrial,
    distance,
    raw_targets,
    read_command,
)
from inputs import TrialInputs, capture_station
from pc_perception import Fixture, SignFilter
from policy import Decision
from settings import MAX_AGE_NS, RAW_MPS, TICK_M
from vehicle import telemetry, wheel_feedback


def test_passive_default_and_mandatory_bounds():
    assert not parse([]).execute
    assert not parse(['--preview']).execute
    with pytest.raises(SystemExit):
        parse(['--execute'])
    with pytest.raises(SystemExit):
        parse(['--check', '--execute'])


def test_sign_requires_independent_frames_to_raise_limit():
    sign = dict(confidence=0.89, box=[25, 35, 65, 75], limit_kmh=50)
    signs = SignFilter()
    assert signs.update([sign], 1) == 30
    assert signs.update([sign], 1) == 30
    assert signs.update([sign], 2) == 30
    assert signs.update([sign], 3) == 50
    assert signs.update([sign, {**sign, 'limit_kmh': 30}], 4) == 30


def test_fixture_reacquisition_and_conflict():
    fixture = Fixture((300, 0, 640, 170))
    fixture.last_box = [321, 17, 378, 43]
    fixture.last_seen_ns = 10
    item = dict(
        box=[409, 18, 463, 41],
        type='vehicle_signal',
        box_confidence=0.92,
        state='green',
    )
    assert fixture.observe(None, [item], 20)[3] == 'FIXTURE_REACQUIRING'
    assert fixture.observe(None, [item], 20)[1] == 'UNKNOWN'
    assert fixture.observe(None, [item, item], 21)[3] == 'NO_UNIQUE_FIXTURE'


def test_camera_timestamp_interpolation():
    assert capture_station([(10, 0.0), (30, 0.002)], 20) == pytest.approx(0.001)
    assert capture_station([(10, 0.0), (30, 0.002)], 9) is None
    assert capture_station([(10, 0.0), (200000010, 0.002)], 20) is None


def test_right_encoder_sign_wrap_and_eta():
    travel = distance([{'position': 1}, {'position': 2**32 - 1}], [2**32 - 1, 1])
    assert travel == pytest.approx((2 * TICK_M, 2 * TICK_M))
    state = [dict(velocity_raw=50), dict(velocity_raw=-50)]
    readings = SimpleNamespace(
        travel=travel,
        state=state,
        raw=(60, 60),
        closed=False,
        work_time=lambda now: 1.0,
    )
    assert wheel_feedback(readings) == pytest.approx((2 * TICK_M, 50 * RAW_MPS, 0))
    decision = Decision('BRAKE_RED', 'TARGET_APPROACH', 0.03, 1, 0.15, 'VISION', 20)
    assert telemetry(readings, decision, None)['eta_s'] == pytest.approx(
        0.10 / (50 * RAW_MPS)
    )
    readings.state = [dict(velocity_raw=0), dict(velocity_raw=0)]
    assert telemetry(readings, decision, None)['eta_s'] is None


@pytest.mark.parametrize(
    ('goal', 'raw', 'reason'),
    [(9, -10, 'GOAL_READBACK_MISMATCH'), (-10, 30, 'ACTUAL_WHEEL_SPEED_OUT_OF_BOUNDS')],
)
def test_fault_evidence(goal, raw, reason):
    c = ClosedLoop(None, None, None, course_m=1.0, deadline_s=100)
    c.raw = (10, 10)
    c.state = [
        dict(id=1, torque=1, watchdog=WATCHDOG_TICKS, goal=10, velocity_raw=10),
        dict(
            id=2,
            torque=1,
            watchdog=WATCHDOG_TICKS,
            goal=goal % (2**32),
            velocity_raw=raw,
        ),
    ]
    assert c.motion_fault(1.0) == 'MOTOR_GOAL_OR_VELOCITY_INVALID'
    assert c.fault_evidence['condition'] == reason and c.fault_evidence['motor_id'] == 2


def test_invalid_commands_and_deadline():
    assert raw_targets(0.03, 0.0) == (int(0.03 / RAW_MPS),) * 2
    with pytest.raises(ValueError):
        read_command(json.dumps(dict(op='drive', seq=1, v_mps=0.06, w_rad_s=0)), 0)
    inputs = TrialInputs('test')
    inputs.confirmed = True
    inputs.operator_expiry = 100
    with pytest.raises(StopTrial, match='OPERATOR_COMMUNICATION_TIMEOUT'):
        inputs.safety(100)


def test_retries_cannot_refresh_camera_stamp():
    inputs = TrialInputs('test')
    stamp = 900_000_000
    data = json.loads(
        json.dumps(
            asdict(
                Observation(
                    stamp,
                    'UNKNOWN',
                    'MISSING',
                    None,
                    30,
                    {'reason': 'MISSING'},
                    None,
                    (),
                )
            )
        )
    )
    inputs.accept_vision(data, stamp)
    assert inputs.vision is None
    inputs.camera_stamps.add(stamp)
    inputs.accept_vision(data, stamp + 1)
    assert inputs.fresh_vision(stamp + 1)
    inputs.accept_vision(data, stamp + MAX_AGE_NS + 1)
    assert not inputs.fresh_vision(stamp + MAX_AGE_NS + 1)


def test_operator_echo_does_not_extend_on_replay():
    inputs = TrialInputs('test')
    inputs.add_status(20)
    message = {'counter': 1, 'echo_ns': 20, 'token': 'test', 'confirm': False}
    inputs.accept_operator(message, 30, False)
    before = inputs.operator_expiry
    inputs.accept_operator(message, 50, False)
    assert before == inputs.operator_expiry
    assert not inputs.confirmed
