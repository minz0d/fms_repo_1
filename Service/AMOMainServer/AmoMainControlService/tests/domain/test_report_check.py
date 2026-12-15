from dataclasses import replace

from amo_main_control.domain.enums import ResultCode, VehicleEventType, VehicleState
from amo_main_control.domain.report_check import (
    Report,
    Stream,
    VehicleView,
    check_report,
    check_status,
)

VIEW = VehicleView(
    epoch='e1',
    last_seq={'event': 10},
    state=VehicleState.IDLE,
    open_dispatch_id=100,
    open_command_ids=frozenset({500}),
)
REPORT = Report(
    producer='VEHICLE',
    event_key='k1',
    vehicle_id=1,
    epoch='e1',
    seq=11,
    dispatch_id=100,
    command_id=500,
    event_type=VehicleEventType.STATE_CHANGED,
    state_from=VehicleState.IDLE,
    state_to=VehicleState.TO_PICKUP,
)


ARRIVED = replace(
    REPORT, event_type=VehicleEventType.ARRIVED, state_from=None, state_to=None
)


def test_valid_report_is_applied() -> None:
    assert check_report(REPORT, VIEW, set()) is ResultCode.APPLIED


def test_each_step_has_its_own_result_code() -> None:
    cases = [
        (REPORT, None, {('VEHICLE', 'k1')}, ResultCode.DUPLICATE),
        (REPORT, None, set(), ResultCode.UNKNOWN_VEHICLE),
        (replace(REPORT, epoch='e0'), VIEW, set(), ResultCode.STALE_EPOCH),
        (replace(REPORT, seq=10), VIEW, set(), ResultCode.OUT_OF_ORDER),
        (replace(ARRIVED, dispatch_id=99), VIEW, set(), ResultCode.OTHER_DISPATCH),
        (replace(ARRIVED, command_id=1), VIEW, set(), ResultCode.UNKNOWN_COMMAND),
        (
            replace(REPORT, state_to=VehicleState.STOPPED_WAIT),
            VIEW,
            set(),
            ResultCode.INVALID_TRANSITION,
        ),
        (
            replace(REPORT, state_from=VehicleState.CHARGING),
            VIEW,
            set(),
            ResultCode.INVALID_TRANSITION,
        ),
    ]
    for report, view, seen, expected in cases:
        assert check_report(report, view, seen) is expected, expected


def test_report_without_command_skips_the_command_check() -> None:
    report = replace(REPORT, command_id=0, event_type=VehicleEventType.ARRIVED)
    assert check_report(report, VIEW, set()) is ResultCode.APPLIED


def test_status_checks_only_the_link_and_counts_its_own_seq() -> None:
    status = replace(
        REPORT, stream=Stream.STATUS, dispatch_id=999, command_id=0, event_type=None
    )
    assert check_status(replace(status, seq=1), VIEW) is ResultCode.APPLIED
    view = replace(VIEW, last_seq={'event': 10, 'status': 50})
    assert check_status(replace(status, seq=50), view) is ResultCode.OUT_OF_ORDER
    # A newer status sample does not make an older-numbered event late.
    assert check_report(REPORT, view, set()) is ResultCode.APPLIED


def test_vehicle_facts_are_kept_whatever_the_dispatch() -> None:
    for kind in (VehicleEventType.EMERGENCY_STOP, VehicleEventType.STOPPED):
        stop = replace(ARRIVED, event_type=kind, dispatch_id=99, command_id=1)
        assert check_report(stop, VIEW, set()) is ResultCode.APPLIED
    moved = replace(REPORT, dispatch_id=99, command_id=1)  # Cancelled dispatch.
    assert check_report(moved, VIEW, set()) is ResultCode.APPLIED


def test_event_about_an_earlier_command_is_judged_by_that_commands_dispatch() -> None:
    """A DEPARTED for the drive home arrives after a new ride was assigned."""
    view = VehicleView(
        epoch='e',
        last_seq={},
        state=VehicleState.TO_DEPOT,
        open_dispatch_id=9,
        open_command_ids=frozenset({12}),
        command_dispatch={11: 0, 12: 9},
    )
    home = Report(
        'VEHICLE', 'k1', 1, 'e', 1, Stream.EVENT, 0, 11, VehicleEventType.DEPARTED
    )
    assert check_report(home, view, set()) is ResultCode.APPLIED
    other = Report(
        'VEHICLE', 'k2', 1, 'e', 2, Stream.EVENT, 7, 0, VehicleEventType.DEPARTED
    )
    assert check_report(other, view, set()) is ResultCode.OTHER_DISPATCH
