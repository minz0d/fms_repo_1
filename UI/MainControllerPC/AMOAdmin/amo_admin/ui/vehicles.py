"""Vehicle list and the operator buttons for the selected vehicle.

Buttons are enabled from the snapshot as a hint only; the server checks every
command again and its refusal is shown as it is. Recall and switching dispatch
off ask for confirmation first.
"""

from __future__ import annotations

from collections.abc import Callable
from datetime import datetime

from PyQt6.QtCore import Qt, pyqtSignal
from PyQt6.QtWidgets import (
    QAbstractItemView,
    QHBoxLayout,
    QLabel,
    QMessageBox,
    QPushButton,
    QTableWidget,
    QTableWidgetItem,
    QVBoxLayout,
    QWidget,
)

from amo_admin.model import Snapshot, Vehicle
from amo_admin.ui import labels

COLUMNS = ('차량', '상태', '연결', '배터리', '배차', '새 호출 불가 사유')


def ask(parent: QWidget, title: str, text: str) -> bool:
    answer = QMessageBox.question(parent, title, text)
    return answer == QMessageBox.StandardButton.Yes


class VehiclePanel(QWidget):
    selected = pyqtSignal(int)
    action = pyqtSignal(str, int, dict)  # action, vehicle id, body

    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.confirm: Callable[[QWidget, str, str], bool] = ask
        self.vehicle: Vehicle | None = None
        self.table = QTableWidget(0, len(COLUMNS))
        self.table.setHorizontalHeaderLabels(COLUMNS)
        self.table.verticalHeader().setVisible(False)
        self.table.setSelectionBehavior(QAbstractItemView.SelectionBehavior.SelectRows)
        self.table.setSelectionMode(QAbstractItemView.SelectionMode.SingleSelection)
        self.table.setEditTriggers(QAbstractItemView.EditTrigger.NoEditTriggers)
        self.table.horizontalHeader().setStretchLastSection(True)
        self.table.cellClicked.connect(self._row_clicked)
        self.detail = QLabel('차량을 고르세요')
        self.detail.setObjectName('muted')
        self.detail.setWordWrap(True)
        self.buttons = {
            'stop': QPushButton('정지'),
            'resume': QPushButton('재개'),
            'restart-approval': QPushButton('재출발 승인'),
            'recall': QPushButton('회수'),
            'dispatch-enabled': QPushButton('배차 끄기'),
        }
        self.buttons['stop'].setObjectName('danger')
        row = QHBoxLayout()
        for name, button in self.buttons.items():
            button.clicked.connect(lambda _=False, n=name: self._press(n))
            row.addWidget(button)
        layout = QVBoxLayout(self)
        layout.addWidget(self.table, 1)
        layout.addWidget(self.detail)
        layout.addLayout(row)

    def show_snapshot(
        self, snapshot: Snapshot, selected: int | None, now: datetime
    ) -> None:
        self.table.setRowCount(len(snapshot.vehicles))
        for r, v in enumerate(snapshot.vehicles):
            battery = '-' if v.battery_percent is None else f'{v.battery_percent:.0f}%'
            cells = (v.number, labels.state(v.status),
                     labels.CONNECTIONS.get(v.connection, v.connection), battery,
                     '켜짐' if v.dispatch_enabled else '꺼짐',
                     labels.unavailable(v.unavailable_reason))  # fmt: skip
            for c, text in enumerate(cells):
                item = QTableWidgetItem(text)
                item.setData(Qt.ItemDataRole.UserRole, v.id)
                self.table.setItem(r, c, item)
            if v.id == selected:
                self.table.selectRow(r)
        self.table.resizeColumnsToContents()
        self.vehicle = snapshot.vehicle(selected) if selected is not None else None
        self._show_detail(now)

    def _row_clicked(self, row: int, _column: int) -> None:
        item = self.table.item(row, 0)
        if item is not None:
            self.selected.emit(int(item.data(Qt.ItemDataRole.UserRole)))

    def _show_detail(self, now: datetime) -> None:
        v = self.vehicle
        for button in self.buttons.values():
            button.setEnabled(v is not None)
        if v is None:
            self.detail.setText('차량을 고르세요')
            return
        connected = v.connection == 'CONNECTED'
        self.buttons['stop'].setEnabled(connected)
        self.buttons['resume'].setEnabled(v.stopped and not v.needs_operator)
        self.buttons['restart-approval'].setEnabled(v.needs_operator and connected)
        self.buttons['recall'].setEnabled(v.dispatch_enabled)
        toggle = '배차 끄기' if v.dispatch_enabled else '배차 켜기'
        self.buttons['dispatch-enabled'].setText(toggle)
        age = v.age_s(now)
        parts = [f'<b>{v.number}</b> · {labels.state(v.status)}']
        if v.stopped:
            parts.append(f'정지: {labels.STOP_REASONS.get(v.stop_reason, "")}')
        if v.needs_operator:
            parts.append('<span style="color:#cf222e">운영자 확인 필요</span>')
        if v.unavailable_reason:
            parts.append(f'새 호출 불가: {labels.unavailable(v.unavailable_reason)}')
        parts.append(f'마지막 보고 {labels.age(age)}')
        self.detail.setText(' · '.join(parts))

    def _press(self, name: str) -> None:
        v = self.vehicle
        if v is None:
            return
        body: dict = {}
        if name == 'recall' and not self.confirm(
            self, '회수', f'{v.number}를 배차에서 빼고 차고로 보냅니다. 계속할까요?'
        ):
            return
        if name == 'dispatch-enabled':
            body = {'enabled': not v.dispatch_enabled}
            if v.dispatch_enabled and not self.confirm(
                self, '배차 끄기', f'{v.number}에 새 호출을 주지 않습니다. 계속할까요?'
            ):
                return
        self.action.emit(name, v.id, body)
