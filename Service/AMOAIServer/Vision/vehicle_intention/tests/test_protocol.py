"""Timestamped protocol sequences, expiry, deglitching, and identity boundaries."""

import pytest

from interfaces.vehicle_lights import FLASH, Intention, Light, Timing
from Service.AMOAIServer.Vision.vehicle_intention.state_machine import IntentionState


def run(
    machine: IntentionState,
    phases: list[tuple[Light, float, int]],
    fps: float = 20,
    start: float = 0.0,
) -> list[dict]:
    frames = []
    for light, length, identifier in phases:
        frames.extend(
            machine.update(start + n / fps, identifier, light, 0.95)
            for n in range(round(length * fps))
        )
        start += round(length * fps) / fps
    return frames


def machine() -> IntentionState:
    return IntentionState(Timing())


@pytest.mark.parametrize(
    ('lamp', 'expected'),
    [(Light.OFF, Intention.NORMAL), (Light.RED, Intention.BRAKING)],
)
def test_steady(lamp, expected):
    rows = run(machine(), [(lamp, 2.0, 1)])
    assert rows[29]['driving_intention'] == Intention.PENDING
    assert rows[30]['driving_intention'] == expected
    assert rows[-1]['intention_valid']


@pytest.mark.parametrize(('pair', 'expected'), FLASH.items())
@pytest.mark.parametrize('fps', [8, 15, 30])
@pytest.mark.parametrize('reverse', [False, True])
def test_each_flashing_protocol(pair, expected, fps, reverse):
    a, b = sorted(pair, reverse=reverse)
    rows = run(machine(), [(a, 0.5, 1), (b, 1.0, 1), (a, 1.0, 1), (b, 0.5, 1)], fps)
    second_edge = round(0.5 * fps) + round(fps)
    before = rows[:second_edge]
    assert all(r['driving_intention'] != expected for r in before)
    assert rows[-1]['driving_intention'] == expected
    assert rows[-1]['transition_count'] >= 3
    assert (
        second_edge / fps
        <= rows[-1]['intention_confirmed_at_s']
        <= (second_edge / fps + 0.15 + 1 / fps)
    )


def test_bad_period_never_confirms_flash():
    rows = run(machine(), [(Light.OFF, 0.4, 1), (Light.LEFT, 0.4, 1)] * 4)
    assert Intention.LEFT not in [r['driving_intention'] for r in rows]


def test_first_phase_can_be_partial_but_not_too_long():
    rows = run(
        machine(), [(Light.OFF, 2.0, 1), (Light.LEFT, 1.0, 1), (Light.OFF, 0.5, 1)]
    )
    assert rows[-1]['driving_intention'] != Intention.LEFT


def test_one_noisy_frame_does_not_change_current_brake():
    rows = run(
        machine(), [(Light.RED, 2.0, 1), (Light.RIGHT, 0.05, 1), (Light.RED, 0.4, 1)]
    )
    assert all(r['driving_intention'] == Intention.BRAKING for r in rows[-9:])


def test_short_and_long_missing_observations():
    state = machine()
    run(state, [(Light.RED, 2.0, 1)])
    rows = run(state, [(Light.UNKNOWN, 0.25, 1)], start=2.0)
    assert not any(r['observation_valid'] for r in rows)
    assert rows[-1]['driving_intention'] == Intention.BRAKING
    rows = run(state, [(Light.UNKNOWN, 1.0, 1)], start=2.25)
    assert rows[-1]['driving_intention'] == Intention.UNKNOWN
    assert not rows[-1]['intention_valid']
    rows = run(state, [(Light.OFF, 1.0, 1)], start=3.25)
    assert rows[-1]['driving_intention'] == Intention.PENDING


def test_incomplete_interruption_blocks_old_flash_history():
    rows = run(
        machine(),
        [
            (Light.OFF, 0.50, 1),
            (Light.LEFT, 0.55, 1),
            (Light.UNKNOWN, 0.40, 1),
            (Light.OFF, 0.50, 1),
        ],
    )
    assert not rows[-1]['intention_valid']
    assert rows[-1]['transition_count'] == 0


@pytest.mark.parametrize(
    ('a', 'b', 'steady', 'end'),
    [
        (Light.OFF, Light.LEFT, Light.OFF, Intention.NORMAL),
        (Light.OFF, Light.RIGHT, Light.RED, Intention.BRAKING),
        (Light.OFF, Light.RED, Light.OFF, Intention.NORMAL),
        (Light.LEFT, Light.RIGHT, Light.RED, Intention.BRAKING),
        (Light.OFF, Light.OFF, Light.RED, Intention.BRAKING),
    ],
)
def test_switch_from_old_behaviour(a, b, steady, end):
    rows = run(machine(), [(a, 0.50, 1), (b, 1.0, 1), (a, 1.0, 1), (steady, 2.0, 1)])
    assert rows[-1]['driving_intention'] == end


def test_target_switch_invalidates_old_sequence():
    rows = run(
        machine(), [(Light.RED, 0.50, 1), (Light.OFF, 1.0, 1), (Light.RED, 0.50, 2)]
    )
    assert rows[-1]['vehicle_id'] == 2
    assert rows[-1]['transition_count'] == 0
    assert rows[-1]['driving_intention'] == Intention.PENDING


def test_duplicate_and_reordered_stamps_do_not_create_edges():
    state = machine()
    state.update(1.0, 1, Light.OFF, 0.95)
    for t in (1.0, 0.9):
        with pytest.raises(ValueError):
            state.update(t, 1, Light.LEFT, 0.95)
    assert state.count == 0


def test_low_confidence_never_becomes_off():
    state = machine()
    for n in range(40):
        row = state.update(n / 20, 1, Light.OFF, 0.30)
    assert not row['observation_valid']
    assert row['stable_taillight_state'] == Light.UNKNOWN
    assert row['driving_intention'] == Intention.UNKNOWN
