"""Offline checks of decision boundaries and captured measurement formats."""

from dataclasses import asdict, replace

import pytest
from contract import Observation, Stripe
from policy import Policy
from settings import (
    GAP_M,
    MAX_BLIND_M,
    MAX_SPEED_MPS,
    NOSE_M,
    braking_distance,
    speed_cap,
)

FIRST = Stripe(0.18, 0.199, 25.88)
SECOND = Stripe(0.61, 0.638, 3.3)


def frame(n, signal='RED', lines=(FIRST, SECOND)):
    return Observation(
        n * 100_000_000,
        signal,
        'TEST',
        None if signal == 'UNKNOWN' else [350, 20, 405, 44],
        50,
        {'reason': 'OBSERVED_STRAIGHT'},
        0.1725,
        lines,
    )


def locked(signal='RED', lines=(FIRST, SECOND)):
    policy = Policy()
    for n in range(1, 6):
        policy.observe(frame(n, signal, lines), 0.0)
    return policy


def decide(policy, obs, station=0.0, speed=0.0, issue=None):
    return policy.step(
        obs,
        now_s=obs.source_ns / 1e9,
        station=station,
        speed=speed,
        lane_v=MAX_SPEED_MPS,
        lane_issue=issue,
        capture_m=station,
    )


def test_invalid_contract():
    with pytest.raises(ValueError):
        Stripe(0.23, 0.28, 22.0)
    with pytest.raises(ValueError):
        replace(frame(1), lamp_box=None)
    with pytest.raises(ValueError):
        replace(frame(1), limit=70)
    with pytest.raises(ValueError):
        replace(frame(1), lane={'reason': 'invalid', 'left_y_m': float('nan')})
    with pytest.raises(ValueError):
        Observation.parse({**asdict(frame(1)), 'version': 0})


def test_duplicate_green_does_not_unlock():
    policy = Policy()
    for _ in range(4):
        policy.observe(frame(1, 'GREEN'), 0.0)
    assert policy.green_count == 1
    assert policy.first.anchor is None
    assert decide(policy, frame(2, 'GREEN')).v_mps == 0.0


def test_independent_anchors_and_blind_zone():
    policy = locked()
    assert policy.first.anchor == FIRST.near_m
    assert policy.second.anchor == SECOND.near_m
    line = Stripe(0.59, 0.618, 3.5)
    d = decide(policy, frame(6, lines=(line,)), 0.02)
    assert d.line_id == 1 and d.source == 'ODOMETRY'
    assert d.gap_m == pytest.approx(FIRST.near_m - 0.02 - NOSE_M)
    assert policy.second.world == pytest.approx(SECOND.near_m)
    assert policy.first.range_at(MAX_BLIND_M + 0.001, 0.1725) == (None, 'LOST')


def test_lost_distant_line_holds_and_recovers():
    p = locked(lines=(SECOND,))
    assert decide(p, frame(6, lines=())).reason == 'LINE_LOST'
    assert decide(p, frame(7, lines=(SECOND,))).state == 'BRAKE_RED'


def test_red_wait_then_green_departure():
    p = locked()
    where = FIRST.near_m - GAP_M - NOSE_M
    assert decide(p, frame(6, lines=()), where).state == 'WAIT_GREEN'
    assert decide(p, frame(7, 'GREEN', ()), where).v_mps == 0
    assert decide(p, frame(8, 'GREEN', ()), where).v_mps == 0
    assert decide(p, frame(9, 'GREEN', ()), where).state == 'CROSS_FIRST'
    assert decide(p, frame(10, 'UNKNOWN', ()), where).v_mps > 0


def test_revoke_if_red_before_crossing():
    p = locked('GREEN')
    assert decide(p, frame(6, 'GREEN')).state == 'CROSS_FIRST'
    assert decide(p, frame(7)).state == 'BRAKE_RED'
    assert not p.released


def test_after_crossing_lane_and_speed_limit():
    p = locked('GREEN', (FIRST,))
    p.released = True
    no_light = frame(6, 'UNKNOWN', ())
    assert decide(p, replace(no_light, limit=30), 0.3).v_mps == 0.03
    assert decide(p, frame(7, 'UNKNOWN', ()), 0.3, issue='LANE_LOST').v_mps == 0
    assert decide(p, frame(8, 'UNKNOWN', ()), 0.3).v_mps == MAX_SPEED_MPS


def test_unknown_without_evidence_does_not_authorize_green():
    p = locked('GREEN', (SECOND,))
    assert decide(p, frame(6, 'GREEN', ())).v_mps == 0
    assert not p.released


def test_second_target_in_blind_zone():
    p = locked('GREEN')
    p.released = True
    p.second.seen_at = SECOND.near_m - 0.18
    where = SECOND.near_m - NOSE_M - GAP_M
    d = decide(p, frame(6, 'UNKNOWN', ()), where)
    assert d.line_id == 2 and d.terminal and d.reason == 'SECOND_LINE_STOP'
    assert d.gap_m == pytest.approx(GAP_M)
    assert d.v_mps == 0


def test_short_spacing_holds():
    p = locked('GREEN', (FIRST, Stripe(0.33, 0.355, 12)))
    p.released = True
    d = decide(p, frame(6, 'UNKNOWN', ()), 0.20)
    assert d.reason == 'INSUFFICIENT_LINE_SPACING' and d.v_mps == 0


def test_dynamic_braking_and_invalid_feedback():
    assert speed_cap(braking_distance(0.025), 0.025) == pytest.approx(0.025)
    assert speed_cap(0.50, 0.01) == MAX_SPEED_MPS
    assert speed_cap(0.001, 0.02) == 0.0
    with pytest.raises(ValueError, match='INVALID_MOTION_INPUT'):
        decide(locked(), frame(6), speed=-0.01)


def test_distant_second_candidate_does_not_command_abrupt_stop():
    p = locked('GREEN', (FIRST,))
    p.released = True
    d = decide(p, frame(6, 'UNKNOWN', (Stripe(0.31, 0.335, 10),)), 0.30)
    assert d.line_id == 2 and d.v_mps > 0
    assert d.reason == 'CONFIRM_SECOND_LINE'
    assert p.second.anchor is None


def test_delayed_control_does_not_renew_authorization():
    p = locked()
    decide(p, frame(6))
    with pytest.raises(ValueError, match='CONTROL_TIMEOUT'):
        decide(p, frame(8))
