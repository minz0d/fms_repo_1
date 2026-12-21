"""A throw-away PostgreSQL container with the Amo DB schema.

The container has no volume and listens on a random loopback port, so these
tests can never reach an existing (classroom) database. The schema is the Amo DB
component's migrations (V1-V26, without `demo/`). Migrations are never edited
here.
"""

from __future__ import annotations

import re
import subprocess
import time
import uuid
from pathlib import Path

import psycopg

IMAGE = 'postgres:17-alpine'  # PostgreSQL 17, as in the team's benchmark.
SERVICE = Path(__file__).resolve().parents[1]
MIGRATIONS = SERVICE.parent / 'AmoDB' / 'migrations'

SEED = """
INSERT INTO map_versions VALUES (1, 'v0.2', 'schematic_v02', 'test', 'test', now());
INSERT INTO places (id, map_version_id, place_key, name, kind, x_m, y_m) VALUES
    (1, 1, 'S1', 'S1', 'STOP', 0.516, 0.913),
    (2, 1, 'S2', 'S2', 'STOP', 1.843, 0.913),
    (3, 1, 'S3', 'S3', 'STOP', 0.653, 0.427),
    (4, 1, 'S4', 'S4', 'STOP', 2.085, 0.255);
INSERT INTO users (id, name, contact, registered_at)
SELECT n, 'Test ' || n, 'test', now() FROM generate_series(1, 3) AS n;
"""


def _run(*args: str, cwd: Path | None = None) -> str:
    return subprocess.run(
        args, check=True, capture_output=True, text=True, cwd=cwd
    ).stdout


def migrations() -> list[str]:
    """SQL of every non-demo migration, in version order."""

    def version(name: str) -> int:
        return int(re.match(r'V(\d+)__', name).group(1))

    files = sorted(MIGRATIONS.glob('V*.sql'), key=lambda p: version(p.name))
    return [p.read_text() for p in files]


class PgServer:
    def __init__(self) -> None:
        self.name = f'amo-test-{uuid.uuid4().hex[:8]}'
        _run(
            'docker', 'run', '--rm', '-d', '--name', self.name,
            '--tmpfs', '/var/lib/postgresql/data',
            '-e', 'POSTGRES_HOST_AUTH_METHOD=trust',
            '-p', '127.0.0.1::5432', IMAGE,
        )  # fmt: skip
        try:
            self.address = _run('docker', 'port', self.name, '5432/tcp').split()[0]
            self._wait()
            self._build_template()
        except BaseException:
            self.stop()
            raise

    def dsn(self, database: str) -> str:
        return f'postgresql://postgres@{self.address}/{database}'

    def _wait(self) -> None:
        deadline = time.monotonic() + 60
        while True:
            try:
                psycopg.connect(self.dsn('postgres'), connect_timeout=2).close()
                return
            except psycopg.OperationalError:
                if time.monotonic() > deadline:
                    raise
                time.sleep(0.2)

    def _build_template(self) -> None:
        self.admin('CREATE DATABASE amo_template')
        for sql in migrations():  # One transaction per migration, like Flyway.
            with psycopg.connect(self.dsn('amo_template')) as conn:
                conn.execute(sql)
        with psycopg.connect(self.dsn('amo_template')) as conn:
            conn.execute(SEED)

    def admin(self, sql: str) -> None:
        with psycopg.connect(self.dsn('postgres'), autocommit=True) as conn:
            conn.execute(sql)

    def new_database(self) -> str:
        name = f'amo_{uuid.uuid4().hex[:8]}'
        self.admin(f'CREATE DATABASE {name} TEMPLATE amo_template')
        return self.dsn(name)

    def stop(self) -> None:
        subprocess.run(['docker', 'rm', '-f', self.name], capture_output=True)
