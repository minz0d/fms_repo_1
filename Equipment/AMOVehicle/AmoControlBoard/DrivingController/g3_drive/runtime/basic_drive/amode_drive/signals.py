"""Signal heads and the stop line rule.

Signal input may be head states ({"heads": {"TL-W": "RED"}}), a controller
phase ({"phase": "EAST_GREEN"}) or the Main Control `signal_latest` record
({"state": {"phase": ...}}). Phases map to heads through the map's
green and yellow phase of each head.
"""

from __future__ import annotations

import json
from dataclasses import dataclass, field

GREEN, YELLOW, RED, UNKNOWN = 'GREEN', 'YELLOW', 'RED', 'UNKNOWN'
STALE_S = 3.0  # Older signal input counts as unknown.
CYCLE = (
    ('NORTH_GREEN', 12.0),
    ('NORTH_YELLOW', 3.0),
    ('ALL_RED', 2.0),
    ('EAST_GREEN', 12.0),
    ('EAST_YELLOW', 3.0),
    ('ALL_RED', 2.0),
)


def phase_at(t: float, offset: float = 0.0) -> str:
    """Phase of the simulated two-phase controller t seconds after its start."""
    total = sum(s for _, s in CYCLE)
    left = (t + offset) % total
    for name, span in CYCLE:
        if left < span:
            return name
        left -= span
    return CYCLE[0][0]


def heads_for(phase: str, phases: dict[str, tuple[str, str]]) -> dict[str, str]:
    out = {}
    for head, (green, yellow) in phases.items():
        out[head] = GREEN if phase == green else YELLOW if phase == yellow else RED
    return out


def parse(text: str, phases: dict[str, tuple[str, str]]) -> dict[str, str]:
    """Head states from one signal message; unknown content gives {}."""
    try:
        doc = json.loads(text)
    except ValueError:
        return {}
    if isinstance(doc, list):
        doc = doc[-1] if doc else {}
    if not isinstance(doc, dict):
        return {}
    if isinstance(doc.get('heads'), dict):
        return {k: str(v).upper() for k, v in doc['heads'].items()}
    phase = doc.get('phase') or (doc.get('state') or {}).get('phase')
    return heads_for(str(phase), phases) if phase else {}


@dataclass(slots=True)
class GateRule:
    """Go or stop at each stop line.

    mode 'signal': stop on red and unknown, and on yellow unless it is too late
    to stop. mode 'stop_and_go' (no signal source): stop, wait, then go.
    Once a gate is passed or committed the decision stays 'go'.
    """

    mode: str = 'signal'
    wait_s: float = 1.5
    committed: set[float] = field(default_factory=set)
    stopped_at: dict[float, float] = field(default_factory=dict)

    def reset(self) -> None:
        self.committed.clear()
        self.stopped_at.clear()

    def go(
        self,
        key: float,
        head: str,
        room: float,
        over_line: bool,
        v: float,
        hard_brake: float,
        now: float,
    ) -> bool:
        """room: front bumper to the stop line (m); over_line: bumper past it."""
        if key in self.committed or over_line:
            self.committed.add(key)
            return True
        if self.mode == 'stop_and_go':
            if v < 0.005 and room < 0.08:  # Stopped at the line.
                since = self.stopped_at.setdefault(key, now)
                if now - since >= self.wait_s:
                    self.committed.add(key)
                    return True
            return False
        # Moving and already too close to stop before the line.
        too_late = v > 0.02 and room < v * v / (2 * hard_brake) + 0.005
        if head == GREEN:
            if too_late:
                self.committed.add(key)  # A later yellow must not stop us here.
            return True
        if head == YELLOW and too_late:
            self.committed.add(key)
            return True
        return False
