"""Staff ride entry and the "출발" fallback (no customer app, no vision check)."""

import pytest
from fastapi.testclient import TestClient
from fms_world import build_world
from staff import EMAIL, PASSWORD, SECRET, sign_in

from amo_main_control.adapters.http.app import create_app
from amo_main_control.adapters.http.staff_routes import StaffApi
from amo_main_control.adapters.mock.accounts import MemoryAccounts
from amo_main_control.adapters.tcp.gateway import FMS_ROUTES, routes
from amo_main_control.application.auth import AuthService
from amo_main_control.domain.enums import RequestStatus, VehicleState


@pytest.fixture
def api():
    fms, link, clock, car1, car2 = build_world()
    accounts = MemoryAccounts()
    accounts.add(EMAIL, 'Ops', 'OPERATOR', PASSWORD)
    staff = StaffApi(
        AuthService(accounts, SECRET), None, fms.operator, fms.rides, fms.perception
    )
    client = TestClient(create_app(staff))
    return client, sign_in(client), fms, link, car1


def test_staff_ride_runs_with_boarding_and_alighting_by_hand(api) -> None:
    client, auth, fms, link, car1 = api
    body = {'pickup': 'S1', 'destination': 'S2', 'idempotencyKey': 'r-1'}
    response = client.post('/api/rides', json=body, headers=auth)
    assert response.status_code == 201, response.text
    request_id = response.json()['requestId']
    assert response.json()['requestStatus'] == 'ASSIGNED'
    again = client.post('/api/rides', json=body, headers=auth)
    assert again.json()['requestId'] == request_id  # Same key, same ride.

    link.pump()
    link.arrive(car1.vehicle_id)
    link.pump()
    vehicle = fms.store.vehicles[car1.vehicle_id]
    assert vehicle.state is VehicleState.WAIT_BOARDING
    check = f'/api/rides/{request_id}/passenger-checks'
    response = client.post(check, json={'checkKind': 'BOARDING'}, headers=auth)
    assert response.status_code == 202, response.text
    link.pump()
    assert vehicle.state is VehicleState.TO_DEST

    link.arrive(car1.vehicle_id)
    link.pump()
    response = client.post(check, json={'checkKind': 'ALIGHTING'}, headers=auth)
    assert response.status_code == 202, response.text
    assert fms.store.requests[request_id].status is RequestStatus.COMPLETED


def test_boarding_too_early_and_bad_input_are_refused(api) -> None:
    client, auth, *_ = api
    response = client.post(
        '/api/rides',
        json={'pickup': 'S1', 'destination': 'S2', 'idempotencyKey': 'r-2'},
        headers=auth,
    )
    request_id = response.json()['requestId']
    check = f'/api/rides/{request_id}/passenger-checks'
    early = client.post(check, json={'checkKind': 'BOARDING'}, headers=auth)
    assert early.status_code == 400 and early.json()['detail'] == 'CHECK_REJECTED'
    bad = client.post(check, json={'checkKind': 'JUMP'}, headers=auth)
    assert bad.status_code == 422
    same = client.post(
        '/api/rides',
        json={'pickup': 'S1', 'destination': 'S1', 'idempotencyKey': 'r-3'},
        headers=auth,
    )
    assert same.status_code == 400


def test_cancel_before_boarding(api) -> None:
    client, auth, fms, *_ = api
    response = client.post(
        '/api/rides',
        json={'pickup': 'S1', 'destination': 'S2', 'idempotencyKey': 'r-4'},
        headers=auth,
    )
    request_id = response.json()['requestId']
    cancel = client.post(f'/api/rides/{request_id}/cancellations', headers=auth)
    assert cancel.status_code == 202
    assert cancel.json() == {'requestStatus': 'CANCELLED'}


def test_ride_routes_need_sign_in_and_a_vehicle_link() -> None:
    accounts = MemoryAccounts()
    accounts.add(EMAIL, 'Ops', 'OPERATOR', PASSWORD)
    client = TestClient(create_app(StaffApi(AuthService(accounts, SECRET))))
    body = {'pickup': 'S1', 'destination': 'S2', 'idempotencyKey': 'r-5'}
    assert client.post('/api/rides', json=body).status_code == 401
    auth = sign_in(client)
    assert client.post('/api/rides', json=body, headers=auth).status_code == 503


def test_fms_port_lets_the_ride_routes_through() -> None:
    allowed = routes(FMS_ROUTES)

    def ok(method: str, path: str) -> bool:
        return any(r.method == method and r.pattern.fullmatch(path) for r in allowed)

    assert ok('POST', '/api/rides')
    assert ok('POST', '/api/rides/12/passenger-checks')
    assert ok('POST', '/api/rides/12/cancellations')
    assert not ok('GET', '/api/rides')
    assert not ok('POST', '/api/rides/12/route-changes')
