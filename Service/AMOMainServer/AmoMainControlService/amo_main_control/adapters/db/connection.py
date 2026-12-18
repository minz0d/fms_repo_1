"""The writer connection: one Main Control per database, checked schema."""

from __future__ import annotations

import time

import psycopg

from amo_main_control.adapters.db.rows import Connection

_LOCK_KEY = 0x414D4F44  # 'AMOD'
_LOCK_WAIT_S = 2.0  # A process that just ended may still hold the lock briefly.
# UTC keeps event keys built from timestamps equal before and after a restart.
_OPTIONS = '-c timezone=UTC -c statement_timeout=5000 -c lock_timeout=5000'
_PARAMS_COLUMN = """
SELECT 1 FROM information_schema.columns
WHERE table_schema = 'public' AND table_name = 'vehicle_commands'
  AND column_name = 'params'
"""


class StoreInUse(RuntimeError):
    """Another Main Control writes to this database."""


class SchemaNotReady(RuntimeError):
    """The database lacks something this adapter needs."""


def open_writer(dsn: str) -> Connection:
    """Connect and take the writer lock, held until the connection closes.

    The store works on records in memory, and two Main Controls would send
    vehicles conflicting commands, so a second writer is refused.
    """
    conn = psycopg.connect(dsn, autocommit=True, connect_timeout=5, options=_OPTIONS)
    try:
        if conn.execute(_PARAMS_COLUMN).fetchone() is None:
            raise SchemaNotReady(
                'vehicle_commands.params (jsonb) is missing; ask the Amo DB owner'
            )
        deadline = time.monotonic() + _LOCK_WAIT_S
        while not _try_lock(conn):
            if time.monotonic() > deadline:
                raise StoreInUse('another Main Control is using this database')
            time.sleep(0.05)
    except BaseException:
        conn.close()
        raise
    return conn


def _try_lock(conn: Connection) -> bool:
    return conn.execute('SELECT pg_try_advisory_lock(%s)', (_LOCK_KEY,)).fetchone()[0]
