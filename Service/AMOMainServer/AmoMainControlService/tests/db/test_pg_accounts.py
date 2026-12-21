"""Stage 5: accounts and sessions in PostgreSQL (amo_accounts, amo_sessions)."""

import psycopg
import pytest
from staff import SECRET

from amo_main_control.adapters.db.accounts import PgAccounts
from amo_main_control.application.auth import AuthError, AuthService, hash_password

PASSWORD = 'correct horse battery'


@pytest.fixture
def accounts(database):
    with PgAccounts(database) as accounts:
        yield accounts, database


def test_sign_in_writes_a_session_and_sign_out_revokes_it(accounts) -> None:
    store, dsn = accounts
    account_id = store.create_staff(
        'ops@amo.test', 'Ops', 'OPERATOR', hash_password(PASSWORD)
    )
    auth = AuthService(store, SECRET)
    token = auth.login('ops@amo.test', PASSWORD).token
    who = auth.verify(f'Bearer {token}')
    assert (who.account_id, who.role) == (account_id, 'OPERATOR')
    with psycopg.connect(dsn) as conn:
        row = conn.execute(
            'SELECT account_id, revoked_at FROM amo_sessions WHERE id = %s',
            (who.session_id,),
        ).fetchone()
    assert row == (account_id, None)
    auth.logout(who)
    with pytest.raises(AuthError):
        auth.verify(f'Bearer {token}')


def test_existing_java_bcrypt_hashes_still_work(accounts) -> None:
    """Spring Security writes $2a$ hashes; the classroom accounts use them."""
    store, _ = accounts
    hashed = hash_password(PASSWORD).replace('$2b$', '$2a$', 1)
    store.create_staff('admin@amo.test', 'Admin', 'ADMIN', hashed)
    assert AuthService(store, SECRET).login('admin@amo.test', PASSWORD)


def test_google_only_operator_cannot_use_a_password(accounts) -> None:
    store, dsn = accounts
    with psycopg.connect(dsn) as conn:
        passenger = conn.execute(
            'INSERT INTO amo_accounts (profile_user_id, email, name, role, status)'
            " VALUES (1, 'g@amo.test', 'G', 'PASSENGER', 'ACTIVE') RETURNING id"
        ).fetchone()[0]
        conn.execute(
            'INSERT INTO amo_accounts (email, name, role, status, google_passenger_id)'
            " VALUES ('g@amo.test', 'G', 'OPERATOR', 'ACTIVE', %s)",
            (passenger,),
        )
    with pytest.raises(AuthError):
        AuthService(store, SECRET).login('g@amo.test', PASSWORD)


def test_the_same_email_twice_is_refused(accounts) -> None:
    store, _ = accounts
    store.create_staff('ops@amo.test', 'Ops', 'OPERATOR', hash_password(PASSWORD))
    with pytest.raises(psycopg.errors.UniqueViolation):
        store.create_staff('ops@amo.test', 'Ops 2', 'ADMIN', hash_password(PASSWORD))
