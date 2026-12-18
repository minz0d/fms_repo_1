"""Inspect incoming Git blobs, including files removed by later commits."""

import argparse
import re
import subprocess
from pathlib import PurePosixPath

MAX_BYTES = 50 * 1024 * 1024
PRIVATE_NAMES = {
    'secrets.h',
    'client_secret.json',
    'google-services.json',
    '.pgpass',
    'local.properties',
    'compose.env',
    'google-login.compose.yaml',
    '.envrc',
}
TOKEN = re.compile(
    rb'-----BEGIN (?:[A-Z0-9 ]+ )?PRIVATE KEY-----'
    rb'|gh[pousr]_[A-Za-z0-9]{30,}|github_pat_[A-Za-z0-9_]{60,}'
    rb'|AKIA[A-Z0-9]{16}|AIza[A-Za-z0-9_-]{35}'
    rb'|xox[baprs]-[A-Za-z0-9-]{20,}'
)


def private_path(name: str) -> bool:
    """Identify device configuration, local environments and key material."""
    path = PurePosixPath(name.lower())
    return (
        path.name in PRIVATE_NAMES
        or path.name == '.env'
        or (path.name.startswith('.env.') and path.name != '.env.example')
        or (path.name.startswith('client_secret_') and path.suffix == '.json')
        or path.suffix in {'.pem', '.p12', '.jks', '.keystore'}
    )


def _git(*args: str) -> bytes:
    return subprocess.check_output(['git', *args])


def inspect_range(base: str, head: str) -> int:
    """Scan changes in base..head and report locations without printing contents."""
    start, end = [
        _git('rev-parse', '--verify', '--end-of-options', ref + '^{commit}')
        .decode()
        .strip()
        for ref in (base, head)
    ]
    commits = _git('rev-list', f'{start}..{end}').decode().splitlines()
    seen = set()
    failures = 0
    for commit in commits:
        diff = _git(
            'diff-tree',
            '--root',
            '-m',
            '-r',
            '--raw',
            '-z',
            '--no-abbrev',
            '--no-commit-id',
            '--no-renames',
            '--diff-filter=AMT',
            commit,
        ).split(b'\0')
        for header, raw in zip(diff[0:-1:2], diff[1::2], strict=True):
            name = raw.decode(errors='replace')
            sha = header.split()[3].decode()
            if private_path(name):
                print(f'{commit[:10]} private file path {name!r}')
                failures += 1
            if sha in seen or header.split()[1] == b'160000':
                continue
            seen.add(sha)
            if int(_git('cat-file', '-s', sha)) > MAX_BYTES:
                print(f'{commit[:10]} over 50 MiB in {name!r}')
                failures += 1
            elif TOKEN.search(_git('cat-file', 'blob', sha)):
                print(f'{commit[:10]} possible credential in {name!r}')
                failures += 1
    print(f'{len(commits)} commits, {len(seen)} blobs, {failures} findings')
    return int(bool(failures))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('base')
    parser.add_argument('head')
    args = parser.parse_args()
    raise SystemExit(inspect_range(args.base, args.head))
