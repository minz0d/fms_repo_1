"""Signal panel: the controller phase and the light each head shows.

Every light comes with its name, so nothing depends on colour alone. A state
older than SIGNAL_STALE_S shows as unknown with its age.
"""

from __future__ import annotations

from datetime import datetime

from PyQt6.QtWidgets import QHBoxLayout, QLabel, QVBoxLayout, QWidget

from amo_admin.signal_state import GREEN, RED, UNKNOWN, YELLOW, SignalState
from amo_admin.ui import labels

SIGNAL_STALE_S = 5.0
LIGHT_COLORS = {GREEN: '#1a7f37', YELLOW: '#bf8700', RED: '#cf222e', UNKNOWN: '#afb8c1'}
LIGHT_NAMES = {GREEN: '초록', YELLOW: '노랑', RED: '빨강', UNKNOWN: '알 수 없음'}
PHASES = {
    'NORTH_GREEN': '북쪽 초록',
    'NORTH_YELLOW': '북쪽 노랑',
    'EAST_GREEN': '서–동 초록',
    'EAST_YELLOW': '서–동 노랑',
    'ALL_RED': '모두 빨강',
}
APPROACHES = {'west': '서쪽 진입', 'north': '북쪽 진입', 'east': '동쪽 진입'}


class SignalPanel(QWidget):
    def __init__(self, heads: dict[str, str], parent=None) -> None:
        """`heads`: head id -> approach (west, north, east), in display order."""
        super().__init__(parent)
        self.controller = QLabel('신호 상태 없음')
        self.controller.setObjectName('muted')
        self.chips: dict[str, QLabel] = {}
        row = QHBoxLayout()
        row.addWidget(QLabel('신호'))
        for head, approach in heads.items():
            chip = QLabel()
            self.chips[head] = chip
            chip.setProperty('approach', APPROACHES.get(approach, approach))
            row.addWidget(chip)
        row.addStretch(1)
        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.addLayout(row)
        layout.addWidget(self.controller)
        self.show_lights((), dict.fromkeys(heads, UNKNOWN), None)

    def show_lights(
        self,
        states: tuple[SignalState, ...],
        lights: dict[str, str],
        now: datetime | None,
    ) -> None:
        for head, chip in self.chips.items():
            light = lights.get(head, UNKNOWN)
            chip.setText(
                f'{head} {chip.property("approach")}: '
                f'<b style="color:{LIGHT_COLORS[light]}">● {LIGHT_NAMES[light]}</b>'
            )
        self.controller.setText(self._controller_text(states, now))

    def _controller_text(self, states, now: datetime | None) -> str:
        if not states:
            return '신호 상태 없음 (신호 제어기 미연결)'
        if len(states) > 1:
            ids = ', '.join(s.signal_id for s in states)
            return f'제어기 {len(states)}대({ids}) · 신호등 매핑이 정해지지 않아 표시 안 함'
        s = states[0]
        age = s.age_s(now) if now else None
        text = f'{s.signal_id} · {PHASES.get(s.phase, s.phase)}'
        if s.mode == 'HOLD':
            text += ' · 고정'
        if s.remaining_ms is not None:
            text += f' · {s.remaining_ms / 1000:.0f}초 남음'
        if age is None or age > SIGNAL_STALE_S:
            text += f' · {labels.age(age)} (오래된 상태)'
        return text
