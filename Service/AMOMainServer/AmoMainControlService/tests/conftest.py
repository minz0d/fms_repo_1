"""Database fixtures for every test folder."""

import subprocess

import pytest
from pg_server import PgServer


@pytest.fixture(scope='session')
def pg_server():
    try:
        subprocess.run(['docker', 'info'], check=True, capture_output=True, timeout=30)
    except (OSError, subprocess.SubprocessError):
        pytest.skip('Docker is not available: PostgreSQL tests not run')
    server = PgServer()
    yield server
    server.stop()


@pytest.fixture
def database(pg_server) -> str:
    """DSN of a fresh database with the Amo DB schema, places and users."""
    return pg_server.new_database()


@pytest.fixture
def open_store(database):
    """Open a PgStore on the test database; all are closed after the test."""
    from amo_main_control.adapters.db.store import PgStore

    stores = []

    def open_one():
        stores.append(PgStore(database))
        return stores[-1]

    yield open_one
    for store in stores:
        store.close()
