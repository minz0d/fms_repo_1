"""Staff sign-in: bcrypt password, a session row, and a JWT naming that session.

The token is HS256 with iss/aud/sub/jti like the earlier server; `jti` is the
`amo_sessions.id`, so signing out (or revoking the row) ends the token at once.
Every request checks the row and the account, not just the signature.
Only ADMIN and OPERATOR accounts that are ACTIVE may sign in here.
"""

from __future__ import annotations

import uuid
from collections.abc import Callable
from dataclasses import dataclass
from datetime import UTC, datetime, timedelta
from typing import Protocol

import bcrypt
import jwt

ISSUER = 'amo-main-control'
AUDIENCE = 'amo-staff'
STAFF_ROLES = frozenset({'ADMIN', 'OPERATOR'})
MIN_SECRET_BYTES = 32
_BCRYPT_MAX_BYTES = 72
# Checked when the account does not exist, so the answer takes as long.
_DUMMY_HASH = bcrypt.hashpw(b'not-a-password', bcrypt.gensalt(rounds=10))


class AuthError(Exception):
    """401 for the client; the code never says which part was wrong."""

    code = 'UNAUTHORIZED'


@dataclass(frozen=True, slots=True)
class Account:
    id: int
    email: str
    name: str
    role: str
    status: str
    password_hash: str | None = None


@dataclass(frozen=True, slots=True)
class Principal:
    account_id: int
    role: str
    session_id: str


@dataclass(frozen=True, slots=True)
class SignIn:
    token: str
    expires_at: datetime
    account: Account


class Accounts(Protocol):
    """amo_accounts and amo_sessions (PgAccounts, MemoryAccounts)."""

    def find_by_email(self, email: str) -> Account | None: ...

    def open_session(
        self, session_id: str, account_id: int, expires_at: datetime
    ) -> None: ...

    def session_account(self, session_id: str, now: datetime) -> Account | None:
        """The account of a session that is not revoked or expired."""
        ...

    def revoke(self, session_id: str, now: datetime) -> None: ...


def hash_password(password: str) -> str:
    data = password.encode()
    if len(data) > _BCRYPT_MAX_BYTES:
        raise ValueError(f'password longer than {_BCRYPT_MAX_BYTES} bytes')
    return bcrypt.hashpw(data, bcrypt.gensalt(rounds=12)).decode()


def _password_ok(password: str, password_hash: str | None) -> bool:
    data = password.encode()
    stored = (password_hash or '').encode()
    if len(data) > _BCRYPT_MAX_BYTES or not stored.startswith(b'$2'):
        bcrypt.checkpw(b'x', _DUMMY_HASH)
        return False
    try:
        return bcrypt.checkpw(data, stored)
    except ValueError:  # A malformed hash in the table.
        return False


def _is_staff(account: Account) -> bool:
    return account.role in STAFF_ROLES and account.status == 'ACTIVE'


class AuthService:
    def __init__(
        self,
        accounts: Accounts,
        secret: str,
        ttl_s: float = 12 * 3600,
        now: Callable[[], datetime] = lambda: datetime.now(UTC),
    ) -> None:
        if len(secret.encode()) < MIN_SECRET_BYTES:
            raise ValueError(f'JWT secret needs at least {MIN_SECRET_BYTES} bytes')
        self.accounts = accounts
        self._secret = secret
        self._ttl = timedelta(seconds=ttl_s)
        self._now = now

    def login(self, email: str, password: str) -> SignIn:
        account = self.accounts.find_by_email(email.strip().lower())
        if account is None:
            _password_ok(password, None)
            raise AuthError('no such account')
        if not _password_ok(password, account.password_hash):
            raise AuthError('wrong password')
        if not _is_staff(account):
            raise AuthError('not an active staff account')
        now = self._now()
        session_id, expires_at = str(uuid.uuid4()), now + self._ttl
        self.accounts.open_session(session_id, account.id, expires_at)
        claims = {
            'iss': ISSUER,
            'aud': AUDIENCE,
            'sub': str(account.id),
            'jti': session_id,
            'role': account.role,
            'iat': int(now.timestamp()),
            'exp': int(expires_at.timestamp()),
        }
        token = jwt.encode(claims, self._secret, algorithm='HS256')
        return SignIn(token, expires_at, account)

    def verify(self, authorization: str) -> Principal:
        """Check an `Authorization: Bearer <jwt>` header value."""
        scheme, _, token = authorization.partition(' ')
        if scheme != 'Bearer' or not token:
            raise AuthError('missing bearer token')
        try:
            claims = jwt.decode(
                token,
                self._secret,
                algorithms=['HS256'],
                audience=AUDIENCE,
                issuer=ISSUER,
                options={'require': ['exp', 'sub', 'jti', 'iss', 'aud']},
            )
        except jwt.PyJWTError as error:
            raise AuthError('bad token') from error
        account = self.accounts.session_account(str(claims['jti']), self._now())
        if account is None or str(account.id) != claims['sub']:
            raise AuthError('session ended')
        if not _is_staff(account):
            raise AuthError('account no longer allowed')
        return Principal(account.id, account.role, str(claims['jti']))

    def logout(self, principal: Principal) -> None:
        self.accounts.revoke(principal.session_id, self._now())
