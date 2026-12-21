"""Bottom tabs: ride requests, operator commands and events."""

from __future__ import annotations

from datetime import datetime

from PyQt6.QtWidgets import (
    QAbstractItemView,
    QHeaderView,
    QTableWidget,
    QTableWidgetItem,
    QTabWidget,
)

from amo_admin.model import Snapshot
from amo_admin.ui import labels


def _table(headers: tuple[str, ...]) -> QTableWidget:
    table = QTableWidget(0, len(headers))
    table.setHorizontalHeaderLabels(headers)
    table.verticalHeader().setVisible(False)
    table.setEditTriggers(QAbstractItemView.EditTrigger.NoEditTriggers)
    header = table.horizontalHeader()
    header.setStretchLastSection(True)
    # Short columns fit their text; the last one takes the rest of the width.
    header.setSectionResizeMode(QHeaderView.ResizeMode.ResizeToContents)
    return table


def _fill(table: QTableWidget, rows: list[tuple[str, ...]]) -> None:
    table.setRowCount(len(rows))
    for r, row in enumerate(rows):
        for c, text in enumerate(row):
            table.setItem(r, c, QTableWidgetItem(text))


def _clock(value: datetime | None) -> str:
    return value.astimezone().strftime('%H:%M:%S') if value else ''


class HistoryTabs(QTabWidget):
    def __init__(self, parent=None) -> None:
        super().__init__(parent)
        self.requests = _table(('호출', '승차', '하차', '상태'))
        self.commands = _table(('시각', '차량', '명령', '대상', '결과'))
        self.events = _table(('시각', '차량', '사건', '내용'))
        self.addTab(self.requests, '호출')
        self.addTab(self.commands, '명령')
        self.addTab(self.events, '사건')

    def show_snapshot(self, snapshot: Snapshot) -> None:
        _fill(self.requests, [
            (str(r.id), labels.place(r.pickup),
             labels.place(r.destination) if r.destination else '-',
             labels.REQUESTS.get(r.status, r.status))
            for r in snapshot.requests
        ])  # fmt: skip
        _fill(self.commands, [
            (_clock(c.issued_at), c.vehicle or '-', labels.command(c.type),
             labels.command_target(c.target or ''),
             labels.command_status(c.status, c.outcome))
            for c in snapshot.commands
        ])  # fmt: skip
        _fill(self.events, [
            (_clock(e.time), e.vehicle or '-', labels.event(e.type),
             labels.event_detail(e.detail or ''))
            for e in snapshot.events
        ])  # fmt: skip
