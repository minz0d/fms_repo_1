"""Small helpers shared by the repositories."""

from __future__ import annotations

from enum import StrEnum
from typing import Any

import psycopg

Connection = psycopg.Connection[tuple[Any, ...]]


def values(kind: type[StrEnum]) -> list[str]:
    return [str(member) for member in kind]


def enum_or_none[E: StrEnum](kind: type[E], value: str | None) -> E | None:
    """The member for a stored code; None for NULL or a code we do not know."""
    return kind(value) if value in values(kind) else None
