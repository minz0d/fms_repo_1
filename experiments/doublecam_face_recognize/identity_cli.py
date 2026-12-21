"""CLI arguments for local SQLite enrollment and verification."""

import argparse
from pathlib import Path

from settings import ROOT


def main() -> None:
    """Parse validated CLI options and execute the local experiment."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--user-id', default='user01')
    parser.add_argument('--display-name', default='테스트 사용자')
    parser.add_argument(
        '--database', type=Path, default=ROOT / 'private_profiles/face_users.sqlite3'
    )
    parser.add_argument('--camera', type=int, default=0)
    parser.add_argument('--samples', type=int, default=15)
    parser.add_argument('--threshold', type=float, default=0.5)
    parser.add_argument('--enroll-now', action='store_true')
    parser.add_argument('--replace-enrollment', action='store_true')
    args = parser.parse_args()
    if args.samples < 5 or not -1 <= args.threshold <= 1:
        parser.error('Need >=5 enrollment samples and cosine threshold in [-1,1]')
    from face_identity_app import run

    try:
        run(args)
    except KeyboardInterrupt:
        pass


def validate_user_id(user_id: str) -> None:
    """Reject invalid external user identifiers before local database access."""
    import re

    if not re.fullmatch(r'[A-Za-z0-9_-]{1,64}', user_id):
        raise ValueError('Use a short ASCII user ID')
