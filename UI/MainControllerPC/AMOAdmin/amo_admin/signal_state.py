"""Signal controller states from the snapshot, and the light each head shows.

`signals[]` carries one entry per controller (keys in interfaces/tcp/README.md).
The road map says which controller phases make each head green or yellow.
Until the SIG board mapping is fixed (maps/README.md) a junction with exactly
one controller uses it for all its heads; otherwise the heads stay unknown.
"""

from __future__ import annotations

from dataclasses import dataclass
from datetime import datetime
from typing import Any

UNKNOWN, GREEN, YELLOW, RED = 'UNKNOWN', 'GREEN', 'YELLOW', 'RED'


@dataclass(frozen=True, slots=True)
class SignalState:
    signal_id: str
    phase: str
    mode: str | None
    remaining_ms: int | None
    received_at: datetime | None

    def age_s(self, now: datetime) -> float | None:
        if self.received_at is None:
            return None
        return max(0.0, (now - self.received_at).total_seconds())


def parse_signals(rows: Any, time) -> tuple[SignalState, ...]:
    """`time` parses a timestamp; malformed rows are skipped."""
    out = []
    for row in rows if isinstance(rows, list) else ():
        state = row.get('state') if isinstance(row, dict) else None
        if not isinstance(state, dict) or not isinstance(state.get('signalId'), str):
            continue
        remaining = state.get('remainingMs')
        out.append(
            SignalState(
                state['signalId'],
                str(state.get('phase') or UNKNOWN),
                state.get('mode') if isinstance(state.get('mode'), str) else None,
                remaining if isinstance(remaining, int) else None,
                time(row.get('receivedAt')),
            )
        )
    return tuple(out)


def head_lights(
    heads: dict[str, tuple[str, ...]],
    states: tuple[SignalState, ...],
    now: datetime,
    stale_s: float,
) -> dict[str, str]:
    """Head id -> GREEN / YELLOW / RED, or UNKNOWN when no fresh state applies."""
    ages = [s.age_s(now) for s in states]
    fresh = [
        s
        for s, age in zip(states, ages, strict=True)
        if age is not None and age <= stale_s
    ]
    if len(states) != 1 or not fresh:
        return dict.fromkeys(heads, UNKNOWN)
    phase = fresh[0].phase
    lights = {}
    for head, phases in heads.items():
        green, yellow = (tuple(phases) + ('', ''))[:2]
        lights[head] = GREEN if phase == green else YELLOW if phase == yellow else RED
    return lights
