"""Sign in to a staff app built on in-memory accounts."""

from fastapi.testclient import TestClient

from amo_main_control.adapters.http.app import create_app
from amo_main_control.adapters.http.staff_routes import StaffApi
from amo_main_control.adapters.mock.accounts import MemoryAccounts
from amo_main_control.application.auth import AuthService

SECRET = 'test-secret-' + 'x' * 32
EMAIL, PASSWORD = 'ops@amo.test', 'correct horse battery'


def staff_app(operations=None, operator=None, accounts=None):
    """The app and its accounts; one ACTIVE operator unless accounts are given."""
    if accounts is None:
        accounts = MemoryAccounts()
        accounts.add(EMAIL, 'Ops', 'OPERATOR', PASSWORD)
    auth = AuthService(accounts, SECRET)
    return create_app(StaffApi(auth, operations, operator)), accounts


def sign_in(client: TestClient, email: str = EMAIL, password: str = PASSWORD):
    response = client.post(
        '/api/auth/login', json={'email': email, 'password': password}
    )
    assert response.status_code == 200, response.text
    return {'Authorization': f'Bearer {response.json()["token"]}'}


def signed_in(operations=None, operator=None):
    """(client, auth headers) for the default operator."""
    app, _ = staff_app(operations, operator)
    client = TestClient(app)
    return client, sign_in(client)
