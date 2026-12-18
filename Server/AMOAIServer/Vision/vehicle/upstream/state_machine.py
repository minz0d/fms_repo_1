"""Capture-time debounce and intention transitions for one selected vehicle."""

import math
from collections import deque
from dataclasses import dataclass, field

from interfaces.vehicle_lights import FLASH, STEADY, Intention, Light, Timing


@dataclass(slots=True)
class IntentionState:
    timing: Timing
    target_id: int | None = None
    stable: Light = Light.UNKNOWN
    phase_start: float | None = None
    phase_start_observed: bool = False
    last_seen: float | None = None
    last_stamp: float | None = None
    confirmed_at: float | None = None
    candidate: Intention = Intention.UNKNOWN
    intention: Intention = Intention.UNKNOWN
    count: int = 0
    history: deque[tuple[float, Light]] = field(default_factory=lambda: deque(maxlen=8))
    pending: tuple[Light, float] | None = None

    def reset(self, target_id: int | None = None) -> None:
        self.target_id = target_id
        self.last_seen = None
        self._invalidate_sequence()
        self._set_intention(Intention.UNKNOWN)

    def _invalidate_sequence(self) -> None:
        self.stable = Light.UNKNOWN
        self.phase_start = None
        self.phase_start_observed = False
        self.pending = None
        self.candidate = Intention.UNKNOWN
        self.count = 0
        self.history.clear()

    def _set_intention(self, value: Intention, t: float | None = None) -> None:
        if value != self.intention:
            self.intention = value
            self.confirmed_at = (
                t if value not in (Intention.UNKNOWN, Intention.PENDING) else None
            )

    def update(
        self, t: float, target_id: int | None, raw: Light, confidence: float
    ) -> dict[str, object]:
        """Update from one capture in seconds and return a JSON-ready snapshot."""
        if not math.isfinite(t) or self.last_stamp is not None and t <= self.last_stamp:
            raise ValueError('Capture timestamps must strictly increase')
        self.last_stamp = t
        if self.target_id != target_id:
            self.reset(target_id)
        valid = (
            target_id is not None
            and raw != Light.UNKNOWN
            and math.isfinite(confidence)
            and self.timing.min_confidence <= confidence <= 1
        )
        gap = t - self.last_seen if self.last_seen is not None else math.inf
        if gap > self.timing.observation_gap_s:
            self._invalidate_sequence()
            if valid or gap > self.timing.unknown_after_s:
                self._set_intention(Intention.UNKNOWN)
        if valid:
            self.last_seen = t
            self._observe(t, raw)
        else:
            self.pending = None
        return self._snapshot(t, raw, confidence, valid)

    def _observe(self, t: float, raw: Light) -> None:
        if raw == self.stable:
            self.pending = None
        else:
            if self.pending is None or self.pending[0] != raw:
                self.pending = (raw, t)
            edge = self.pending[1]
            if t - edge >= self.timing.debounce_s - 1e-8:
                self._transition(raw, edge, t)
        if self.phase_start is None:
            self._set_intention(Intention.PENDING)
            return
        age = t - self.phase_start
        # Allow a plausible edge already being debounced to finish.
        if self.pending is not None:
            age = self.pending[1] - self.phase_start
        if age > self.timing.max_phase_s + 1e-8:
            self.candidate = STEADY.get(self.stable, Intention.UNKNOWN)
            self.count = 0
            self._set_intention(
                Intention.PENDING
                if self.intention != self.candidate
                else self.intention
            )
        if self.pending is None and age >= self.timing.steady_s - 1e-8:
            self._set_intention(STEADY.get(self.stable, Intention.UNKNOWN), t)

    def _transition(self, light: Light, edge: float, t: float) -> None:
        prior = self.stable
        pair = FLASH.get(frozenset((prior, light)), Intention.UNKNOWN)
        valid_edge = False
        if self.phase_start is not None:
            age = edge - self.phase_start
            valid_edge = (
                self.timing.full_phase(age)
                if self.phase_start_observed
                else age <= self.timing.max_phase_s + 1e-8
            )
        if pair != Intention.UNKNOWN and valid_edge:
            self.count = self.count + 1 if self.candidate == pair else 1
            self.candidate = pair
        else:
            self.count = 0
            self.candidate = Intention.UNKNOWN
        self.stable = light
        self.phase_start = edge
        self.phase_start_observed = prior != Light.UNKNOWN
        self.history.append((edge, light))
        self.pending = None
        self._set_intention(self.candidate if self.count >= 2 else Intention.PENDING, t)

    def _snapshot(
        self, t: float, raw: Light, confidence: float, valid: bool
    ) -> dict[str, object]:
        gap_valid = (
            self.last_seen is not None
            and t - self.last_seen <= self.timing.observation_gap_s
        )
        return {
            'vehicle_id': self.target_id,
            'taillight_state': raw,
            'stable_taillight_state': self.stable,
            'taillight_confidence': confidence if math.isfinite(confidence) else None,
            'observation_valid': valid,
            'observation_age_ms': None
            if self.last_seen is None
            else (t - self.last_seen) * 1000,
            'state_started_at_s': self.phase_start,
            'state_duration_s': None
            if self.phase_start is None
            else t - self.phase_start,
            'candidate_intention': self.candidate,
            'driving_intention': self.intention,
            'intention_valid': self.confirmed_at is not None and gap_valid,
            'intention_confirmed_at_s': self.confirmed_at,
            'transition_count': self.count,
            'state_history': list(self.history),
        }
