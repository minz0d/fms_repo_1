"""Alert column: vehicles that need the operator first, then warning events.

The research (관제 기술조사) shows one operator watching many vehicles reacts to
requests and alerts rather than watching every vehicle, so these come first.
"""

from __future__ import annotations

from datetime import datetime

from PyQt6.QtCore import pyqtSignal
from PyQt6.QtWidgets import (
    QFrame,
    QLabel,
    QListWidget,
    QPushButton,
    QVBoxLayout,
    QWidget,
)

from amo_admin.model import Snapshot, Vehicle
from amo_admin.ui import labels

WARNINGS = frozenset({
    'NEEDS_OPERATOR', 'LINK_LOST', 'STATE_MISMATCH', 'EMERGENCY_STOP',
    'COMMAND_NO_ACK', 'COMMAND_SEND_FAILED', 'STATE_ADOPTED', 'VEHICLE_STUCK',
})  # fmt: skip


def reason(v: Vehicle) -> str:
    if v.connection != 'CONNECTED':
        return '연결 끊김 · 다시 연결되면 재출발 승인 필요'
    if v.needs_operator and v.stopped:
        return f'비상 정지({labels.STOP_REASONS.get(v.stop_reason, "")}) · 확인 후 승인'
    if v.needs_operator:
        return '재연결·이동 실패·상태 불일치 · 확인 후 승인'
    if v.stuck_since is not None and not v.stopped:
        return '운행 중인데 움직이지 않음 · 현장에서 차량 위치와 앞을 확인'
    return f'정지: {labels.STOP_REASONS.get(v.stop_reason, "")}'


class AlertPanel(QWidget):
    selected = pyqtSignal(int)
    action = pyqtSignal(str, int, dict)

    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.setMinimumWidth(260)
        self.heading = QLabel('확인이 필요한 차량')
        self.heading.setObjectName('title')
        self.cards = QVBoxLayout()
        self.empty = QLabel('없음')
        self.empty.setObjectName('muted')
        self.events = QListWidget()
        layout = QVBoxLayout(self)
        layout.addWidget(self.heading)
        layout.addWidget(self.empty)
        layout.addLayout(self.cards)
        title = QLabel('최근 경고')
        title.setObjectName('title')
        layout.addWidget(title)
        layout.addWidget(self.events, 1)

    def show_snapshot(self, snapshot: Snapshot, now: datetime) -> None:
        while self.cards.count():
            widget = self.cards.takeAt(0).widget()
            if widget is not None:
                widget.deleteLater()
        attention = [v for v in snapshot.vehicles if v.needs_attention]
        self.heading.setText(f'확인이 필요한 차량 ({len(attention)})')
        self.empty.setVisible(not attention)
        for v in attention:
            self.cards.addWidget(self._card(v))
        self.events.clear()
        for e in snapshot.events:
            if e.type in WARNINGS:
                when = e.time.astimezone().strftime('%H:%M:%S') if e.time else ''
                self.events.addItem(
                    f'{when}  {e.vehicle or "-"}  {labels.event(e.type)}'
                )

    def _card(self, v: Vehicle) -> QFrame:
        card = QFrame()
        card.setObjectName('alert' if v.needs_operator else 'card')
        layout = QVBoxLayout(card)
        title = QPushButton(f'{v.number} · {labels.state(v.status)}')
        title.setFlat(True)
        title.clicked.connect(lambda _=False, i=v.id: self.selected.emit(i))
        text = QLabel(reason(v))
        text.setWordWrap(True)
        layout.addWidget(title)
        layout.addWidget(text)
        if v.needs_operator and v.connection == 'CONNECTED':
            approve = QPushButton('재출발 승인')
            approve.clicked.connect(
                lambda _=False, i=v.id: self.action.emit('restart-approval', i, {})
            )
            layout.addWidget(approve)
        elif v.stopped and not v.needs_operator:
            resume = QPushButton('재개')
            resume.clicked.connect(
                lambda _=False, i=v.id: self.action.emit('resume', i, {})
            )
            layout.addWidget(resume)
        return card
