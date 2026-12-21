"""Check the six wire patterns against the receiver and the Pinky SetLed contract."""

import json

import pytest

from Equipment.AMOVehicle.AmoControlBoard.DrivingController.tail_lights.controller import (
    Controller,
    Motion,
)
from Equipment.AMOVehicle.AmoControlBoard.DrivingController.tail_lights.pixels import (
    Mapping,
    RearLights,
)
from interfaces.vehicle_lights import MODEL_LABELS, PATTERNS, Intention, Light
from Service.AMOAIServer.Vision.vehicle_intention.tracks import TrackDecoder


@pytest.mark.parametrize(
    ('motion', 'expected'),
    [
        (Motion(0.05), Intention.NORMAL),
        (Motion(0.0), Intention.BRAKING),
        (Motion(0.03, brake=True, turn='left'), Intention.BRAKING),
        (Motion(0.05, acceleration_mps2=-0.08), Intention.BRAKING),
        (Motion(-0.03, acceleration_mps2=0.07), Intention.BRAKING),
        (Motion(-0.03, turn='right'), Intention.REVERSING),
        (Motion(-0.03, brake=True, emergency=True), Intention.EMERGENCY),
        (Motion(0.05, turn='left'), Intention.LEFT),
        (Motion(0.05, turn='right'), Intention.RIGHT),
        (Motion(0.05, 0.12, turn='none'), Intention.NORMAL),
        (Motion(0.03, 0.13), Intention.LEFT),
        (Motion(0.03, -0.13), Intention.RIGHT),
    ],
)
def test_motion_priority(motion, expected):
    assert motion.intention() == expected


@pytest.mark.parametrize(
    'invalid',
    [
        {'speed_mps': float('nan')},
        {'speed_mps': True},
        {'speed_mps': 0, 'brake': 'false'},
        {'speed_mps': 0, 'turn': 'bad'},
    ],
)
def test_bad_inputs(invalid):
    with pytest.raises(ValueError):
        Motion(**invalid)


def test_turn_hysteresis_and_phase_reset():
    c = Controller()
    assert c.step(1, Motion(0.04, 0.14)) == Light.LEFT
    assert c.step(1.2, Motion(0.04, 0.08)) == Light.LEFT
    assert c.step(1.4, Motion(0.04, 0.04)) == Light.OFF
    assert c.step(1.6, Motion(0.04, -0.11)) == Light.RIGHT
    assert c.step(1.8, Motion(0.04, brake=True)) == Light.RED
    assert c.step(1.9, Motion(0.04, -0.11)) == Light.RIGHT
    assert c.step(2.4) == Light.OFF and c.mode == Intention.UNKNOWN
    assert c.step(3.2, Motion(0.04, -0.11)) == Light.RIGHT
    with pytest.raises(ValueError):
        c.step(2.0)


@pytest.mark.parametrize(
    'mode,first,second',
    [
        (Intention.NORMAL, Light.OFF, Light.OFF),
        (Intention.BRAKING, Light.RED, Light.RED),
        (Intention.LEFT, Light.LEFT, Light.OFF),
        (Intention.RIGHT, Light.RIGHT, Light.OFF),
        (Intention.EMERGENCY, Light.RED, Light.OFF),
        (Intention.REVERSING, Light.LEFT, Light.RIGHT),
    ],
)
@pytest.mark.parametrize('fps', [8, 15, 30])
def test_transmitter_to_legacy_detection_decoder(mode, first, second, fps):
    c, decoder = Controller(), TrackDecoder()
    labels = {v: k for k, v in MODEL_LABELS.items()}
    for n in range(fps * 4):
        t = n / fps
        light = c.step(t, mode)
        assert light == (first if (n // fps) % 2 == 0 else second)
        row = decoder.process(
            dict(
                timestamp=t,
                detections=[
                    dict(
                        track_id=7,
                        observed_light_state=labels[light],
                        temporal_state='unknown',
                        confidence=0.9,
                    )
                ],
            )
        )
        result = json.loads(json.dumps(row))['tracks'][0]
        if result['intention_valid']:
            assert result['driving_intention'] == mode
        assert not result['vehicle_confirmed']
    assert result['intention_valid'] and result['driving_intention'] == mode
    assert mode in PATTERNS


def test_invalid_mapping():
    for left, right in [
        ([], [1]),
        ([1], [1]),
        ([1, 1], [2]),
        ([-1], [3]),
        ([True], [2]),
    ]:
        with pytest.raises(ValueError):
            Mapping(left, right)


def test_only_mapped_rear_pixels_change_and_partial_failure_retries():
    requests = []

    def send(request):
        requests.append(request)
        if len(requests) == 2:
            raise TimeoutError

    lights = RearLights(Mapping([4, 5], [0, 1]), send)
    with pytest.raises(TimeoutError):
        lights.show(Light.LEFT)
    assert lights.applied is None
    lights.show(Light.LEFT)
    lights.show(Light.LEFT)
    assert requests[:2] == requests[2:]
    lights.show(Light.RIGHT)
    lights.show(Light.RED)
    lights.show(Light.OFF)
    assert [(r['pixels'], r['r'], r['g'], r['b']) for r in requests[2:]] == [
        ([0, 1], 0, 0, 0),
        ([4, 5], 255, 255, 0),
        ([4, 5], 0, 0, 0),
        ([0, 1], 255, 255, 0),
        ([4, 5, 0, 1], 255, 0, 0),
        ([4, 5, 0, 1], 0, 0, 0),
    ]
    assert all(r['command'] == 'set_pixel' for r in requests)
