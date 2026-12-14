"""Nearest forward selection and track-ownership rejection on synthetic geometry."""

from Service.AMOAIServer.Vision.vehicle_intention.targeting import (
    ForwardTracker,
    Selection,
    Vehicle,
    tail_owner,
)

FRONT = (280.0, 220.0, 370.0, 375.0)
FAR = (240.0, 170.0, 279.0, 267.0)
SIDE = (490.0, 100.0, 630.0, 435.0)


def test_ignores_large_adjacent_vehicle():
    tracker = ForwardTracker(Selection())
    _, best = tracker.update([(SIDE, 0.99), (FAR, 0.98), (FRONT, 0.9)], 0, 640, 480)
    assert best.box == FRONT


def test_picks_nearest_while_rejecting_short_challenger():
    tracker = ForwardTracker(Selection())
    _, best = tracker.update([(FAR, 0.9)], 0.0, 640, 480)
    identifier = best.track_id
    for t in (0.1, 0.2, 0.3):
        _, best = tracker.update([(FAR, 0.9), (FRONT, 0.91)], t, 640, 480)
        assert best.track_id == identifier
    _, best = tracker.update([(FAR, 0.9), (FRONT, 0.91)], 0.4, 640, 480)
    assert best.box == FRONT and best.track_id != identifier


def test_missing_target_is_not_current_and_does_not_fake_other_box():
    tracker = ForwardTracker(Selection())
    _, best = tracker.update([(FRONT, 0.9)], 0.0, 640, 480)
    identifier = best.track_id
    _, missing = tracker.update([], 0.15, 640, 480)
    assert missing is None and tracker.target_id == identifier
    _, best = tracker.update([(FRONT, 0.91)], 0.2, 640, 480)
    assert best.track_id == identifier
    _, best = tracker.update([], 0.801, 640, 480)
    assert best is None and tracker.target_id is None


def test_two_boxes_cannot_both_claim_the_same_light():
    a = Vehicle(1, FRONT, 0.9, 0.0)
    b = Vehicle(2, (308.0, 220.0, 410.0, 358.0), 0.91, 0.0)
    ambiguous = (315.0, 265.0, 331.0, 275.0)
    exclusive = (288.0, 265.0, 301.0, 275.0)
    assert tail_owner(ambiguous, [a, b], Selection()) is None
    assert tail_owner(exclusive, [a, b], Selection()) == 1
