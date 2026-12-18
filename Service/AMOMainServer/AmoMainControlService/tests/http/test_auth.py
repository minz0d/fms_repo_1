"""Stage 5: staff sign-in, session check and sign-out."""

from datetime import UTC, datetime, timedelta

import jwt
import pytest
from fastapi.testclient import TestClient
from staff import EMAIL, PASSWORD, SECRET, sign_in, staff_app

from amo_main_control.adapters.mock.accounts import MemoryAccounts
from amo_main_control.application.auth import AUDIENCE, ISSUER, AuthService


@pytest.fixture
def app():
    accounts = MemoryAccounts()
    accounts.add(EMAIL, 'Ops', 'OPERATOR', PASSWORD)
    accounts.add('rider@amo.test', 'Rider', 'PASSENGER', PASSWORD)
    accounts.add('new@amo.test', 'New', 'OPERATOR', PASSWORD, status='PENDING')
    app, _ = staff_app(lambda: {'vehicles': []}, accounts=accounts)
    return TestClient(app), accounts


def login(client, email, password):
    return client.post('/api/auth/login', json={'email': email, 'password': password})


def test_login_returns_a_token_that_opens_the_snapshot(app) -> None:
    client, _ = app
    response = login(client, ' OPS@amo.test ', PASSWORD)  # Case and spaces.
    body = response.json()
    assert response.status_code == 200
    assert body['account'] == {'id': 1, 'name': 'Ops', 'role': 'OPERATOR'}
    assert body['expiresAt'].endswith('Z')
    auth = {'Authorization': f'Bearer {body["token"]}'}
    assert client.get('/api/operations', headers=auth).json() == {'vehicles': []}


@pytest.mark.parametrize(
    ('email', 'password'),
    [
        (EMAIL, 'wrong password'),
        ('nobody@amo.test', PASSWORD),
        ('rider@amo.test', PASSWORD),  # Passengers use the Web Service.
        ('new@amo.test', PASSWORD),  # Not approved yet.
        (EMAIL, 'x' * 100),  # Longer than bcrypt takes: refused, not 500.
    ],
)
def test_refused_sign_ins_all_look_the_same(app, email, password) -> None:
    client, _ = app
    response = login(client, email, password)
    assert (response.status_code, response.json()) == (
        401, {'detail': 'UNAUTHORIZED'},
    )  # fmt: skip


def test_logout_ends_the_token(app) -> None:
    client, _ = app
    auth = sign_in(client)
    assert client.post('/api/auth/logout', headers=auth).status_code == 204
    assert client.get('/api/operations', headers=auth).status_code == 401


def test_suspending_an_account_ends_its_tokens(app) -> None:
    client, accounts = app
    auth = sign_in(client)
    accounts.set_status(1, 'SUSPENDED')
    assert client.get('/api/operations', headers=auth).status_code == 401


def _forged(secret: str, **changes) -> dict:
    now = datetime.now(UTC)
    claims = {
        'iss': ISSUER,
        'aud': AUDIENCE,
        'sub': '1',
        'jti': 'not-a-session',
        'exp': int((now + timedelta(hours=1)).timestamp()),
    } | changes
    return {'Authorization': f'Bearer {jwt.encode(claims, secret, "HS256")}'}


def test_tokens_that_must_not_work(app) -> None:
    client, accounts = app
    real = sign_in(client)['Authorization'].split()[1]
    session = jwt.decode(real, options={'verify_signature': False})['jti']
    bad = [
        {},
        {'Authorization': real},  # No "Bearer".
        {'Authorization': 'Bearer garbage'},
        _forged('another-secret-' + 'y' * 32, jti=session),
        _forged(SECRET),  # Signed right, but no such session.
        _forged(SECRET, jti=session, sub='2'),  # Someone else's session.
        _forged(SECRET, jti=session, aud='amo-passenger'),
        _forged(SECRET, jti=session, exp=0),
    ]
    for headers in bad:
        assert client.get('/api/operations', headers=headers).status_code == 401


def test_expired_session_row_is_refused() -> None:
    accounts = MemoryAccounts()
    accounts.add(EMAIL, 'Ops', 'ADMIN', PASSWORD)
    now = [datetime.now(UTC)]
    auth = AuthService(accounts, SECRET, ttl_s=3600, now=lambda: now[0])
    token = auth.login(EMAIL, PASSWORD).token
    assert auth.verify(f'Bearer {token}').role == 'ADMIN'
    now[0] += timedelta(hours=2)  # The row expired; the JWT clock is real time.
    with pytest.raises(Exception, match='session ended'):
        auth.verify(f'Bearer {token}')


def test_a_short_secret_is_refused() -> None:
    with pytest.raises(ValueError):
        AuthService(MemoryAccounts(), 'short')


def test_health_needs_no_token(app) -> None:
    client, _ = app
    assert client.get('/api/health').json() == {'status': 'UP'}
