"""amo_accounts and amo_sessions in PostgreSQL (schema V4, V18).

Google-only operator accounts (V18, no password) cannot sign in with a password,
so only primary accounts are looked up by e-mail.
"""

from __future__ import annotations

from datetime import datetime
from types import TracebackType

import psycopg
from psycopg_pool import ConnectionPool, PoolTimeout

from amo_main_control.application.auth import Account

_COLUMNS = 'a.id, a.email, a.name, a.role, a.status, a.password_hash'
_BY_EMAIL = f"""
SELECT {_COLUMNS} FROM amo_accounts a
WHERE a.email = %s AND a.google_passenger_id IS NULL
"""
_BY_SESSION = f"""
SELECT {_COLUMNS} FROM amo_sessions s JOIN amo_accounts a ON a.id = s.account_id
WHERE s.id = %s AND s.revoked_at IS NULL AND s.expires_at > %s
"""


class AccountsUnavailable(Exception):
    """The database cannot be reached now (503)."""


class PgAccounts:
    """Use as a context manager; owns a small connection pool."""

    def __init__(self, dsn: str, timeout_s: float = 5.0) -> None:
        self._pool = ConnectionPool(
            dsn,
            min_size=1,
            max_size=2,
            timeout=timeout_s,
            open=False,
            check=ConnectionPool.check_connection,
            kwargs={'connect_timeout': 5, 'options': '-c statement_timeout=5000'},
        )

    def __enter__(self) -> PgAccounts:
        self._pool.open()
        return self

    def __exit__(
        self,
        kind: type[BaseException] | None,
        error: BaseException | None,
        trace: TracebackType | None,
    ) -> None:
        self._pool.close()

    def _run(self, sql: str, params: tuple) -> tuple | None:
        try:
            with self._pool.connection() as conn:
                return conn.execute(sql, params).fetchone()
        except (psycopg.OperationalError, PoolTimeout) as error:
            raise AccountsUnavailable(str(error)) from error

    def find_by_email(self, email: str) -> Account | None:
        row = self._run(_BY_EMAIL, (email,))
        return None if row is None else Account(*row)

    def open_session(
        self, session_id: str, account_id: int, expires_at: datetime
    ) -> None:
        self._run(
            'INSERT INTO amo_sessions (id, account_id, expires_at)'
            ' VALUES (%s, %s, %s) RETURNING id',
            (session_id, account_id, expires_at),
        )

    def session_account(self, session_id: str, now: datetime) -> Account | None:
        row = self._run(_BY_SESSION, (session_id, now))
        return None if row is None else Account(*row)

    def revoke(self, session_id: str, now: datetime) -> None:
        self._run(
            'UPDATE amo_sessions SET revoked_at = %s'
            ' WHERE id = %s AND revoked_at IS NULL RETURNING id',
            (now, session_id),
        )

    def create_staff(self, email: str, name: str, role: str, password_hash: str) -> int:
        """Add an ADMIN or OPERATOR account (used by the account command)."""
        row = self._run(
            'INSERT INTO amo_accounts (email, name, password_hash, role, status)'
            " VALUES (%s, %s, %s, %s, 'ACTIVE') RETURNING id",
            (email, name, password_hash, role),
        )
        return row[0]
