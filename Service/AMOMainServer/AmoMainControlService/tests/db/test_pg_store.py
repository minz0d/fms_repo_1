"""PostgreSQL store: all-or-nothing transactions, one writer, kept refusals."""

import psycopg
import pytest
from fms_world import build_world

from amo_main_control.adapters.db.connection import SchemaNotReady, StoreInUse
from amo_main_control.adapters.db.store import PgStore
from amo_main_control.application.messages import VehicleStatusReport
from amo_main_control.domain.enums import (
    CommandType,
    RequestStatus,
    ResultCode,
    VehicleState,
)


@pytest.fixture
def pg_world(open_store):
    return build_world(open_store())


def count(dsn: str, table: str) -> int:
    with psycopg.connect(dsn) as conn:
        return conn.execute(f'SELECT count(*) FROM {table}').fetchone()[0]


def test_failed_transaction_changes_nothing_and_sends_nothing(
    pg_world, database
) -> None:
    fms, link, _, car1, _ = pg_world
    vehicle, sent = fms.store.vehicles[car1.vehicle_id], len(link.sent)
    commands = dict(fms.store.commands)
    with pytest.raises(RuntimeError), fms.store.transaction():
        vehicle.stopped = True
        fms.ctx.issue(vehicle, 0, CommandType.RESUME)
        fms.ctx.event('TEST', 'test-1', vehicle_id=vehicle.id)
        raise RuntimeError('boom')
    fms.ctx.flush()
    assert len(link.sent) == sent  # Never on the wire without a record.
    assert not vehicle.stopped and fms.store.commands == commands
    assert count(database, 'vehicle_commands') == len(commands)
    assert ('MAIN_CONTROL', 'test-1') not in fms.store.event_keys


def test_refused_write_rolls_back_the_whole_ride(pg_world, database) -> None:
    fms, link, *_ = pg_world
    with pytest.raises(psycopg.errors.ForeignKeyViolation):
        fms.rides.request_ride(99, 'k1', 'S1', 'S2')  # No such user.
    assert fms.store.requests == {} and count(database, 'service_requests') == 0
    request = fms.rides.request_ride(1, 'k1', 'S1', 'S2')  # Still works.
    assert request.status is RequestStatus.ASSIGNED


def test_lost_database_connection_is_reopened(pg_world, database) -> None:
    fms, link, _, car1, _ = pg_world
    with psycopg.connect(database, autocommit=True) as admin:
        admin.execute(
            'SELECT pg_terminate_backend(pid) FROM pg_stat_activity'
            ' WHERE datname = current_database() AND pid <> pg_backend_pid()'
        )
    request = fms.rides.request_ride(1, 'k1', 'S1', 'S2')
    assert request.status is RequestStatus.ASSIGNED
    link.pump()
    assert fms.store.vehicles[car1.vehicle_id].state is VehicleState.TO_PICKUP


def test_second_main_control_is_refused(pg_world, database) -> None:
    with pytest.raises(StoreInUse):
        PgStore(database)


def test_missing_params_column_is_explained(database) -> None:
    with psycopg.connect(database) as conn:
        conn.execute('ALTER TABLE vehicle_commands DROP COLUMN params')
    with pytest.raises(SchemaNotReady, match='vehicle_commands.params'):
        PgStore(database)


def test_report_of_an_unknown_vehicle_is_kept_as_an_event(pg_world, database) -> None:
    fms, link, _, car1, _ = pg_world
    stop = fms.store.vehicles[car1.vehicle_id]
    link.cars[999] = car1
    car1.vehicle_id = 999
    link.emergency_stop(999)
    assert fms.store.events[-1].result_code is ResultCode.UNKNOWN_VEHICLE
    assert not stop.stopped
    with psycopg.connect(database) as conn:
        row = conn.execute(
            "SELECT vehicle_id, details->'reported'->>'vehicleId'"
            ' FROM operation_events ORDER BY id DESC LIMIT 1'
        ).fetchone()
    assert row == (None, '999')


def test_status_samples_are_stored_as_telemetry(pg_world, database) -> None:
    fms, link, _, car1, _ = pg_world
    before = count(database, 'telemetry_samples')
    code = fms.reports.on_status(
        VehicleStatusReport(
            car1.vehicle_id, car1.epoch, 50, VehicleState.IDLE, 1.0, 2.0, 0.5, 0.1, 7.4
        )
    )
    assert code is ResultCode.APPLIED
    assert count(database, 'telemetry_samples') == before + 1
