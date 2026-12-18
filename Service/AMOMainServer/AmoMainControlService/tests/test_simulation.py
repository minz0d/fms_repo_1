"""Stage 5: simulation mode end to end, over the FMS TCP port (simulated only)."""

import asyncio
from contextlib import ExitStack

import pytest
from tcp_client import exchange, legacy_request

from amo_main_control.adapters.http.app import create_app
from amo_main_control.adapters.tcp.gateway import FMS_ROUTES, TcpGateway, routes
from amo_main_control.config import Settings
from amo_main_control.domain.enums import RequestStatus, VehicleState
from amo_main_control.runtime import DEV_ADMIN_EMAIL, ConfigError, Runtime, build

PASSWORD = 'simulation password'


def simulation(settings: Settings | None = None) -> tuple[Runtime, ExitStack]:
    stack = ExitStack()
    settings = settings or Settings(simulation=True, dev_password=PASSWORD)
    return build(settings, stack), stack


def test_rides_are_served_from_start_to_finish() -> None:
    runtime, stack = simulation()
    with stack:
        sim = runtime.simulator
        for _ in range(240):  # Four simulated minutes.
            sim.step(1.0)
        store = sim.fms.store
        assert len(store.vehicles) == 4
        done = [
            r for r in store.requests.values() if r.status is RequestStatus.COMPLETED
        ]
        assert len(done) >= 3
        assert all(
            v.connected and not v.awaiting_restart for v in store.vehicles.values()
        )


def test_operator_stops_a_simulated_car_over_tcp() -> None:
    runtime, stack = simulation()
    sim = runtime.simulator
    for _ in range(40):  # The first ride is under way.
        sim.step(1.0)
    moving = next(c for c in sim.link.cars.values() if c.drive is not None)

    async def main():
        gateway = TcpGateway(
            create_app(runtime.staff), routes(FMS_ROUTES), '127.0.0.1', 0
        )
        await gateway.start()
        try:
            login = legacy_request('POST', '/api/auth/login', body={
                'email': DEV_ADMIN_EMAIL, 'password': PASSWORD,
            })  # fmt: skip
            token = (await exchange(gateway.port, [login]))[1]['token']
            stop = f'/api/vehicles/{moving.vehicle_id}/stop'
            answer = await exchange(gateway.port, [legacy_request('POST', stop, token)])
            for _ in range(5):
                sim.step(1.0)
            snap = legacy_request('GET', '/api/operations', token)
            return answer, await exchange(gateway.port, [snap])
        finally:
            await gateway.close()

    with stack:
        x, y = moving.x_m, moving.y_m
        (status, body), (_, snapshot) = asyncio.run(main())
        assert status == 202 and body['commandId'] > 0
        assert (moving.x_m, moving.y_m) == (x, y)  # Halted before the next move.
        assert moving.halted
        shown = next(v for v in snapshot['vehicles'] if v['id'] == moving.vehicle_id)
        assert shown['stopReason'] == 'OPERATOR'
        assert shown['status'] in {s.value for s in VehicleState}
        assert {v['vehicleNo'] for v in snapshot['vehicles']} == {
            'PINKY-01', 'PINKY-02', 'PINKY-03', 'PINKY-04',
        }  # fmt: skip
        assert any(e['type'] == 'OPERATOR_COMMAND' for e in snapshot['events'])


def test_without_database_or_simulation_only_health_is_served() -> None:
    runtime, stack = simulation(Settings())
    with stack:
        assert runtime == Runtime()


def test_a_database_needs_a_jwt_secret() -> None:
    with pytest.raises(ConfigError):
        build(Settings(db_dsn='postgresql://127.0.0.1:1/none'), ExitStack())


def test_settings_never_print_secrets() -> None:
    settings = Settings(db_dsn='postgresql://u:pw@h/db', jwt_secret='s' * 40,
                        dev_password='dev pass')  # fmt: skip
    assert 'pw' not in repr(settings) and 'dev pass' not in repr(settings)
    assert 's' * 40 not in repr(settings)
