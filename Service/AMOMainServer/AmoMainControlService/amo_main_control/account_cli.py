"""Add a staff account (ADMIN or OPERATOR) to the database in AMO_DB_DSN.

    uv run amo-main-control-account --email ops@example.com --name 관제 --role OPERATOR

The password is asked twice on the terminal and never echoed or printed.
Use it on your own development database; classroom accounts are left alone.
"""

from __future__ import annotations

import argparse
import getpass
import os
import sys

import psycopg

from amo_main_control.adapters.db.accounts import PgAccounts
from amo_main_control.application.auth import STAFF_ROLES, hash_password

MIN_PASSWORD = 10


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--email', required=True)
    parser.add_argument('--name', required=True)
    parser.add_argument('--role', choices=sorted(STAFF_ROLES), default='OPERATOR')
    args = parser.parse_args(argv)
    dsn = os.environ.get('AMO_DB_DSN', '')
    if not dsn:
        print('AMO_DB_DSN is not set.', file=sys.stderr)
        return 2
    password = getpass.getpass('Password: ')
    if len(password) < MIN_PASSWORD:
        print(f'Use at least {MIN_PASSWORD} characters.', file=sys.stderr)
        return 2
    if getpass.getpass('Again: ') != password:
        print('The passwords differ.', file=sys.stderr)
        return 2
    try:
        password_hash = hash_password(password)
    except ValueError as error:
        print(error, file=sys.stderr)
        return 2
    with PgAccounts(dsn) as accounts:
        try:
            account_id = accounts.create_staff(
                args.email.strip().lower(), args.name, args.role, password_hash
            )
        except psycopg.errors.UniqueViolation:
            print('An account with this e-mail exists already.', file=sys.stderr)
            return 1
    print(f'Created {args.role} account {account_id}.')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
