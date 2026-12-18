"""Simulated two-phase signal controller for the F-17 junction (simulated only).

Cycles NORTH_GREEN -> NORTH_YELLOW -> ALL_RED -> EAST_GREEN -> EAST_YELLOW ->
ALL_RED with the same phase names and plan fields as the real controller
(signal_latest), so the snapshot looks the same as with a real board.
"""

from __future__ import annotations

from dataclasses import dataclass
from datetime import datetime
from typing import Any

from amo_main_control.application.snapshot_format import utc


@dataclass(frozen=True, slots=True)
class SignalPlan:
    north_green_ms: int = 12_000
    east_green_ms: int = 12_000
    yellow_ms: int = 3_000
    all_red_ms: int = 2_000

    def cycle(self) -> tuple[tuple[str, int], ...]:
        return (
            ('NORTH_GREEN', self.north_green_ms),
            ('NORTH_YELLOW', self.yellow_ms),
            ('ALL_RED', self.all_red_ms),
            ('EAST_GREEN', self.east_green_ms),
            ('EAST_YELLOW', self.yellow_ms),
            ('ALL_RED', self.all_red_ms),
        )


class MockSignalController:
    def __init__(
        self,
        heads: dict[str, tuple[str, str]],
        signal_id: str = 'SIG-SIM',
        plan: SignalPlan | None = None,
    ) -> None:
        """`heads`: head id -> (green phase, yellow phase), from the road map."""
        self.heads = dict(heads)
        self.signal_id = signal_id
        self.plan = plan or SignalPlan()
        self._index, self._left_ms, self._uptime_ms, self._seq = 0, 0.0, 0.0, 0
        self._left_ms = self.plan.cycle()[0][1]
        self.updated_at: datetime | None = None

    @property
    def phase(self) -> str:
        return self.plan.cycle()[self._index][0]

    @property
    def remaining_ms(self) -> int:
        return max(0, round(self._left_ms))

    def step(self, dt: float, now: datetime | None = None) -> None:
        self._uptime_ms += dt * 1000
        self._left_ms -= dt * 1000
        cycle = self.plan.cycle()
        while self._left_ms <= 0:
            self._index = (self._index + 1) % len(cycle)
            self._left_ms += cycle[self._index][1]
        self._seq += 1
        self.updated_at = now

    def head_state(self, head_id: str) -> str:
        """GREEN, YELLOW or RED for one signal head; unknown heads show RED."""
        green, yellow = self.heads.get(head_id, ('', ''))
        if self.phase == green:
            return 'GREEN'
        return 'YELLOW' if self.phase == yellow else 'RED'

    def snapshot(self) -> list[dict[str, Any]]:
        """`signals[]` of the operations snapshot (same keys as the database)."""
        if self.updated_at is None:
            return []
        p = self.plan
        return [
            {
                'receivedAt': utc(self.updated_at),
                'state': {
                    'signalId': self.signal_id,
                    'seq': self._seq,
                    'phase': self.phase,
                    'mode': 'AUTO',
                    'holdTarget': None,
                    'remainingMs': self.remaining_ms,
                    'uptimeMs': round(self._uptime_ms),
                    'plan': {
                        'northGreenMs': p.north_green_ms,
                        'eastGreenMs': p.east_green_ms,
                        'yellowMs': p.yellow_ms,
                        'allRedMs': p.all_red_ms,
                        'eastYellowMs': p.yellow_ms,
                        'partnerEastMs': 0,
                    },
                    'planPending': False,
                    'lastCommand': None,
                    'commandResult': None,
                },
            }
        ]
