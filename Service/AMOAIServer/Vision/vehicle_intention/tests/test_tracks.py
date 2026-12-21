"""Regression checks for the car-light-test per-frame format."""

import pytest

from Service.AMOAIServer.Vision.vehicle_intention.tracks import TrackDecoder


def test_missing_is_not_off_and_identity_is_local():
    decoder = TrackDecoder()
    for i in range(17):
        row = decoder.process(
            dict(
                timestamp=i / 10,
                detections=[
                    dict(track_id=1, state='red_light', confidence=0.9),
                    dict(track_id=2, state='light_off', confidence=0.9),
                    dict(track_id=None, state='right_yellow', confidence=0.9),
                ],
            )
        )
    assert [s['driving_intention'] for s in row['tracks']] == [
        'BRAKING_OR_STOPPED',
        'NORMAL',
    ]
    missing = decoder.process(dict(timestamp=2.0, detections=[]))
    assert all(
        not s['observation_valid'] and not s['intention_valid']
        for s in missing['tracks']
    )
    gone = decoder.process(dict(timestamp=2.3, detections=[]))
    assert all(s['driving_intention'] == 'UNKNOWN' for s in gone['tracks'])
    assert decoder.machines == {}


def test_duplicate_track_or_clock_cannot_advance_decoder():
    decoder = TrackDecoder()
    item = dict(track_id=1, state='red_light', confidence=0.9)
    decoder.process(dict(timestamp=0, detections=[item]))
    for row in [
        dict(timestamp=0, detections=[item]),
        dict(timestamp=0.1, detections=[item, item]),
        dict(timestamp=0.1, timestamp_source='receipt_monotonic', detections=[item]),
    ]:
        with pytest.raises(ValueError):
            decoder.process(row)
    assert decoder.machines[1].last_stamp == 0
