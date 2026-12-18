"""Stage 4: a restart of the process keeps the state."""

import dataclasses
import json
import subprocess
import sys
from pathlib import Path

import pytest
from fms_world import PLACES, build_world, start_fms

from amo_main_control.adapters.mock.mock_vehicle import MockVehicleLink
from amo_main_control.application.messages import VehicleEventReport
from amo_main_control.application.ride_service import IdempotencyConflict
from amo_main_control.domain.enums import (
    CheckKind,
    CheckResult,
    CommandStatus,
    CommandType,
    DispatchStatus,
    RequestStatus,
    ResultCode,
    StopReason,
    VehicleEventType,
    VehicleState,
)

TESTS = Path(__file__).resolve().parents[1]


@pytest.fixture
def running(open_store):
    """A world on PostgreSQL and a function that restarts its Main Control."""
    stores = [open_store()]
    fms, link, clock, car1, car2 = build_world(stores[0])

    def restart():
        stores.pop().close()
        stores.append(open_store())
        return start_fms(link, clock, stores[0])

    return fms, link, clock, car1, car2, restart


def check(fms, request_id, vehicle_id, kind, key):
    fms.perception.on_passenger_check(
        request_id, vehicle_id, kind, CheckResult.CONFIRMED, key
    )


def test_every_record_is_the_same_after_a_restart(running) -> None:
    fms, link, _, car1, _, restart = running
    fms.rides.request_ride(1, 'k1', 'S1', 'S2')
    fms.rides.request_ride(2, 'k2', 'S3', 'S4')
    waiting = fms.rides.request_ride(3, 'k3', 'S2', 'S1')
    link.pump()
    link.arrive(car1.vehicle_id)
    old, new = fms.store, restart().store
    assert new.requests == old.requests and new.requests[waiting.id].wait_reason
    for dispatch in old.dispatches.values():  # The DB keeps microseconds.
        dispatch.pickup_eta_s = round(dispatch.pickup_eta_s, 6)
    assert new.dispatches == old.dispatches
    assert new.commands == old.commands
    for vid, vehicle in old.vehicles.items():
        before, after = dataclasses.asdict(vehicle), dataclasses.asdict(
            new.vehicles[vid]
        )  # fmt: skip
        percent = before.pop('battery').percent
        assert after.pop('battery').percent == pytest.approx(percent)
        assert after == before


def test_ride_continues_when_main_control_restarts_at_every_step(running) -> None:
    fms, link, _, car1, _, restart = running
    vid = car1.vehicle_id
    rid = fms.rides.request_ride(1, 'k1', 'S1', 'S2').id
    fms = restart()
    link.pump()
    fms = restart()
    link.arrive(vid)
    fms = restart()
    link.pump()
    fms = restart()
    check(fms, rid, vid, CheckKind.BOARDING, 'b')
    fms = restart()
    link.pump()
    link.arrive(vid)
    link.pump()
    fms = restart()
    check(fms, rid, vid, CheckKind.ALIGHTING, 'a')
    link.pump()
    fms = restart()
    assert fms.store.requests[rid].status is RequestStatus.COMPLETED
    assert fms.store.vehicles[vid].state is VehicleState.TO_DEPOT
    assert [d.status for d in fms.store.dispatches.values()] == [
        DispatchStatus.COMPLETED
    ]


def test_killed_process_leaves_a_usable_database(database, open_store) -> None:
    result = subprocess.run(
        [sys.executable, str(TESTS / 'db' / 'crash_ride.py'), database],
        capture_output=True,
        text=True,
        cwd=TESTS,
        env={'PYTHONPATH': str(TESTS)},
    )
    assert result.returncode == 9, result.stderr
    ids = json.loads(result.stdout)
    store = open_store()
    vehicle, request = store.vehicles[ids['vehicle']], store.requests[ids['request']]
    assert vehicle.state is VehicleState.WAIT_BOARDING and vehicle.connected
    assert request.status is RequestStatus.ASSIGNED
    fms = start_fms(MockVehicleLink(PLACES), lambda: vehicle.last_report_at, store)
    check(fms, request.id, vehicle.id, CheckKind.BOARDING, 'b')
    assert request.status is RequestStatus.IN_PROGRESS


def test_emergency_hold_survives_a_restart(running) -> None:
    fms, link, _, car1, _, restart = running
    link.emergency_stop(car1.vehicle_id, StopReason.OBSTACLE)
    fms = restart()
    vehicle = fms.store.vehicles[car1.vehicle_id]
    assert vehicle.stopped and vehicle.awaiting_restart
    assert vehicle.stop_reason is StopReason.OBSTACLE
    request = fms.rides.request_ride(1, 'k1', 'S3', 'S1')  # car1 is nearest.
    dispatch = fms.store.open_dispatch_of_request(request.id)
    assert dispatch.vehicle_id != car1.vehicle_id


def test_command_never_sent_before_the_crash_is_not_sent_again(running) -> None:
    fms, link, clock, car1, _, restart = running
    link.send = lambda message: None  # The process dies before sending.
    fms.rides.request_ride(1, 'k1', 'S1', 'S2')
    del link.send
    fms = restart()
    fms.ctx.flush()
    assert link.sent == []  # Only the operator's approval may send it.
    clock.advance(6)
    link.publish_status()
    fms.tick()
    assert fms.store.vehicles[car1.vehicle_id].awaiting_restart
    lost = [c for c in fms.store.commands.values() if c.vehicle_id == car1.vehicle_id]
    assert [(c.type, c.status) for c in lost] == [
        (CommandType.MOVE_TO, CommandStatus.FAILED)
    ]


def test_old_and_repeated_reports_are_refused_after_a_restart(running) -> None:
    fms, link, _, car1, _, restart = running
    link.emergency_stop(car1.vehicle_id)
    seq = next(car1.event_seq)
    key = fms.store.events[-1].event_key.split('/')[1]
    fms = restart()

    def stop(event_key: str, number: int) -> ResultCode:
        return fms.reports.on_event(
            VehicleEventReport(
                event_key=event_key,
                vehicle_id=car1.vehicle_id,
                dispatch_id=0,
                command_id=0,
                epoch=car1.epoch,
                seq=number,
                type=VehicleEventType.STOPPED,
            )
        )

    assert stop(key, seq) is ResultCode.DUPLICATE
    assert stop('other', seq - 1) is ResultCode.OUT_OF_ORDER
    assert stop('new', seq) is ResultCode.APPLIED


def test_same_call_after_a_restart_is_still_the_same_request(running) -> None:
    fms, _, _, _, _, restart = running
    first = fms.rides.request_ride(1, 'k1', 'S1', 'S2')
    fms.rides.cancel(first.id, 1)
    fms = restart()
    assert fms.rides.request_ride(1, 'k1', 'S1', 'S2').id == first.id
    with pytest.raises(IdempotencyConflict):
        fms.rides.request_ride(1, 'k1', 'S1', 'S4')
