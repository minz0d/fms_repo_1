"""Main window: alerts on the left, the fleet map, vehicles and history.

Above the map a row of check boxes shows or hides the road map layers.

The window only draws snapshots and forwards button presses to the API; it
keeps no fleet state of its own except which vehicle is selected.
"""

from __future__ import annotations

from datetime import UTC, datetime

from PyQt6.QtCore import Qt
from PyQt6.QtWidgets import (
    QApplication,
    QCheckBox,
    QHBoxLayout,
    QLabel,
    QMainWindow,
    QPushButton,
    QSplitter,
    QVBoxLayout,
    QWidget,
)

from amo_admin.api import FmsApi
from amo_admin.model import Snapshot
from amo_admin.road_map import RoadMap
from amo_admin.signal_state import head_lights
from amo_admin.ui import labels
from amo_admin.ui.alerts import AlertPanel
from amo_admin.ui.fleet_map import FleetMap
from amo_admin.ui.map_layers import LAYERS
from amo_admin.ui.signals import SIGNAL_STALE_S, SignalPanel
from amo_admin.ui.tables import HistoryTabs
from amo_admin.ui.vehicles import VehiclePanel


class MainWindow(QMainWindow):
    def __init__(self, api: FmsApi, road: RoadMap) -> None:
        super().__init__()
        self.api = api
        self.snapshot = Snapshot()
        self.selected: int | None = None
        self.setWindowTitle('AMoDE 관제')
        self.resize(1400, 860)
        labels.set_places({p.id: p.name for p in road.places if p.name})
        self.alerts = AlertPanel()
        self.map = FleetMap(road)
        self.layer_boxes: dict[str, QCheckBox] = {}
        self.signals = SignalPanel({h.id: h.kind for h in road.signals})
        self.vehicles = VehiclePanel()
        self.history = HistoryTabs()
        self.title = QLabel('AMoDE 관제')
        self.title.setObjectName('title')
        self.link_label = QLabel('연결 중…')
        self.notice = QLabel('')
        self.notice.setWordWrap(True)
        self.account = QLabel('')
        self.account.setObjectName('muted')
        self.logout = QPushButton('로그아웃')
        self.logout.clicked.connect(api.sign_out)
        self.setCentralWidget(self._layout())
        self.alerts.selected.connect(self.select)
        self.map.vehicle_clicked.connect(self.select)
        self.vehicles.selected.connect(self.select)
        self.alerts.action.connect(self.send)
        self.vehicles.action.connect(self.send)
        api.snapshot.connect(self.show_snapshot)
        api.link.connect(self.show_link)
        api.command_done.connect(self.show_command)
        api.signed_in.connect(self.show_account)

    def _layout(self) -> QWidget:
        top = QHBoxLayout()
        for widget in (self.title, self.link_label):
            top.addWidget(widget)
        top.addStretch(1)
        top.addWidget(self.account)
        top.addWidget(self.logout)
        right = QSplitter(Qt.Orientation.Vertical)
        right.addWidget(self.vehicles)
        right.addWidget(self.history)
        middle = QSplitter(Qt.Orientation.Horizontal)
        middle.addWidget(self.alerts)
        middle.addWidget(self._map_box())
        middle.addWidget(right)
        middle.setSizes([280, 640, 480])
        root = QWidget()
        layout = QVBoxLayout(root)
        layout.addLayout(top)
        layout.addWidget(self.notice)
        layout.addWidget(middle, 1)
        return root

    def _map_box(self) -> QWidget:
        row = QHBoxLayout()
        row.addWidget(QLabel(f'{self.map.road.map_id} v{self.map.road.version}'))
        for key, (label, _) in LAYERS.items():
            box = QCheckBox(label)
            box.setChecked(True)
            box.toggled.connect(lambda on, key=key: self.map.set_layer(key, on))
            self.layer_boxes[key] = box
            row.addWidget(box)
        row.addStretch(1)
        box = QWidget()
        layout = QVBoxLayout(box)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.addLayout(row)
        layout.addWidget(self.map, 1)
        layout.addWidget(self.signals)
        return box

    def closeEvent(self, event) -> None:  # noqa: N802 - Qt name
        super().closeEvent(event)
        QApplication.quit()  # Closing the window ends the app (and its session).

    def select(self, vehicle_id: int) -> None:
        self.selected = vehicle_id
        self.show_snapshot(self.snapshot)

    def send(self, action: str, vehicle_id: int, body: dict) -> None:
        number = getattr(self.snapshot.vehicle(vehicle_id), 'number', vehicle_id)
        self.notice.setText(f'{number}: {labels.ACTIONS[action]} 보내는 중…')
        self.api.command(action, vehicle_id, **body)

    def show_snapshot(self, snapshot: Snapshot) -> None:
        self.snapshot = snapshot
        now = datetime.now(UTC)
        self.alerts.show_snapshot(snapshot, now)
        self.map.show_snapshot(snapshot, self.selected, now)
        heads = self.map.road.head_phases()
        lights = head_lights(heads, snapshot.signals, now, SIGNAL_STALE_S)
        self.map.show_lights(lights)
        self.signals.show_lights(snapshot.signals, lights, now)
        self.vehicles.show_snapshot(snapshot, self.selected, now)
        self.history.show_snapshot(snapshot)

    def show_link(self, ok: bool) -> None:
        if ok:
            self.link_label.setObjectName('muted')
            self.link_label.setText(datetime.now().strftime('갱신 %H:%M:%S'))
        else:
            self.link_label.setObjectName('bad')
            self.link_label.setText('서버 응답 없음 · 화면이 멈춘 상태입니다')
        self.link_label.style().polish(self.link_label)

    def show_command(self, action: str, vehicle_id: int, status: int, code: str):
        number = getattr(self.snapshot.vehicle(vehicle_id), 'number', vehicle_id)
        name = labels.ACTIONS.get(action, action)
        if 200 <= status < 300:
            self.notice.setText(
                f'{number}: {name} 보냄. 실제 결과는 차량 상태와 명령 탭에서 확인하세요.'
            )
        else:
            self.notice.setText(f'{number}: {name} 거부 · {labels.detail(code)}')

    def show_account(self, account: dict) -> None:
        self.account.setText(f'{account.get("name", "")} ({account.get("role", "")})')
