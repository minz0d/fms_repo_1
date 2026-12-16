"""The main window draws a snapshot and turns clicks into commands."""

import copy
from datetime import UTC, datetime, timedelta

import pytest
from PyQt6.QtCore import QObject, pyqtSignal
from samples import SNAPSHOT

from amo_admin import model
from amo_admin.road_map import load
from amo_admin.ui.window import MainWindow

ROAD = load()


class FakeApi(QObject):
    snapshot = pyqtSignal(object)
    link = pyqtSignal(bool)
    command_done = pyqtSignal(str, int, int, str)
    signed_in = pyqtSignal(dict)

    def __init__(self) -> None:
        super().__init__()
        self.sent: list[tuple] = []

    def command(self, action, vehicle_id, **body) -> None:
        self.sent.append((action, vehicle_id, body))

    def sign_out(self) -> None:
        pass


@pytest.fixture
def window(qtbot):
    api = FakeApi()
    win = MainWindow(api, ROAD)
    qtbot.addWidget(win)
    win.show()
    document, now = copy.deepcopy(SNAPSHOT), datetime.now(UTC)
    for vehicle, age in zip(document['vehicles'], (0, 1, 25), strict=False):
        when = now - timedelta(seconds=age)
        vehicle['lastReportAt'] = when.isoformat().replace('+00:00', 'Z')
    api.snapshot.emit(model.parse(document, now))
    return win, api


def vehicle_items(win):
    return [i for i in win.map.scene().items() if i.data(0) is not None]


def test_snapshot_is_drawn_everywhere(window) -> None:
    win, _ = window
    ids = {i.data(0) for i in vehicle_items(win)}
    assert ids == {1, 2, 3}  # PINKY-04 has no position yet.
    assert win.alerts.heading.text() == '확인이 필요한 차량 (2)'
    assert win.vehicles.table.rowCount() == 4
    assert win.vehicles.table.item(2, 5).text() == '배차 꺼짐'
    assert win.history.commands.item(1, 4).text() == '실패 (NO_ACK)'
    assert win.history.requests.item(0, 3).text() == '배차됨'
    assert win.alerts.events.count() == 1  # Only warnings, not DEPARTED.


def test_old_positions_are_marked(window) -> None:
    win, _ = window
    texts = [i.toPlainText() for i in win.map.scene().items()
             if hasattr(i, 'toPlainText')]  # fmt: skip
    assert 'PINKY-03\n대기 · 25초 전' in texts  # Silent for 25 s.
    assert 'PINKY-01\n승차지 이동' in texts  # Current: no age shown.


def test_buttons_follow_the_selected_vehicle(window) -> None:
    win, api = window
    win.select(2)  # Emergency stop, waiting for approval.
    buttons = win.vehicles.buttons
    assert buttons['restart-approval'].isEnabled()
    assert not buttons['resume'].isEnabled()
    buttons['restart-approval'].click()
    assert api.sent == [('restart-approval', 2, {})]
    win.select(3)  # Disconnected and out of dispatch.
    assert (
        not buttons['stop'].isEnabled() and not buttons['restart-approval'].isEnabled()
    )
    assert buttons['dispatch-enabled'].text() == '배차 켜기'
    buttons['dispatch-enabled'].click()
    assert api.sent[-1] == ('dispatch-enabled', 3, {'enabled': True})


def test_recall_asks_first(window) -> None:
    win, api = window
    win.select(1)
    win.vehicles.confirm = lambda *_: False
    win.vehicles.buttons['recall'].click()
    assert api.sent == []
    win.vehicles.confirm = lambda *_: True
    win.vehicles.buttons['recall'].click()
    assert api.sent == [('recall', 1, {})]


def test_alert_card_approves_directly(window, qtbot) -> None:
    win, api = window
    from PyQt6.QtWidgets import QPushButton

    approve = [
        b for b in win.alerts.findChildren(QPushButton) if b.text() == '재출발 승인'
    ]
    assert len(approve) == 1  # PINKY-03 is disconnected: no approval offered.
    approve[0].click()
    assert api.sent == [('restart-approval', 2, {})]


def test_refusal_is_explained(window) -> None:
    win, api = window
    api.command_done.emit('recall', 2, 409, 'PASSENGER_ON_BOARD')
    assert '승객이 타고 있어' in win.notice.text()
    api.link.emit(False)
    assert '서버 응답 없음' in win.link_label.text()


def test_layer_boxes_toggle_the_map(window) -> None:
    win, _ = window
    win.layer_boxes['lanes'].setChecked(False)
    assert not win.map.layers['lanes'].isVisible()
    win.layer_boxes['lanes'].setChecked(True)
    assert win.map.layers['lanes'].isVisible()


def test_vehicles_are_redrawn_without_touching_the_map(window) -> None:
    win, api = window
    before = len(win.map.scene().items())
    api.snapshot.emit(win.snapshot)
    assert len(win.map.scene().items()) == before


def test_login_dialog_is_prefilled_from_the_given_account(qtbot) -> None:
    from amo_admin.api import FmsApi
    from amo_admin.net.client import Server
    from amo_admin.ui.login import LoginDialog

    dialog = LoginDialog(
        FmsApi(), Server('127.0.0.1', 18087), email='admin@amo.local', password='pw'
    )
    qtbot.addWidget(dialog)
    assert dialog.email.text() == 'admin@amo.local'
    assert dialog.password.text() == 'pw'


def test_event_details_and_commands_read_in_korean() -> None:
    from amo_admin.ui import labels

    labels.set_places({})  # Place names are tested on their own below.

    assert labels.event('INTERSECTION_HOLD') == '교차로·합류 대기'
    assert labels.event('SOMETHING_NEW') == 'SOMETHING_NEW'  # Never hidden.
    assert labels.event_detail('to=S2 lanes=9 eta=64 avoid=left_in_b') == (
        '목적지 S2 · 차로 9 · 예상(초) 64 · 회피 left_in_b'
    )
    assert labels.event_detail('zone=merge-YL-N after=PINKY-03') == (
        '구역 북쪽 합류 · 먼저 지나는 차 PINKY-03'
    )
    assert labels.event_detail('command=MOVE_TO from=IDLE state=TO_PICKUP') == (
        '대기 → 승차지 이동 · 명령 이동'
    )
    assert labels.event_detail('MAIN_CONTROL') == 'MAIN_CONTROL'
    assert labels.command_target('INTERSECTION_WAIT') == '교차로 대기'
    assert labels.command_target('DEPOT DEPOT') == '차고'
    assert labels.command_target('PICKUP S7') == '승차 S7'


def test_a_vehicle_held_at_a_junction_does_not_ask_for_the_operator() -> None:
    from amo_admin.model import Vehicle

    held = Vehicle(
        1, 'PINKY-01', 'TO_PICKUP', 'CONNECTED', stop_reason='INTERSECTION_WAIT'
    )
    stopped = Vehicle(2, 'PINKY-02', 'TO_PICKUP', 'CONNECTED', stop_reason='OPERATOR')
    assert not held.needs_attention
    assert stopped.needs_attention


def test_places_show_their_names(window) -> None:
    from amo_admin.ui import labels

    assert labels.place('S8') == '학교(S8)'
    assert labels.place('X9') == 'X9'
    assert labels.command_target('PICKUP S8') == '승차 학교(S8)'
    assert labels.event_detail('to=S2 lanes=9') == '목적지 병원(S2) · 차로 9'
    assert labels.command_target('DEPOT DEPOT') == '차량 대기소(DEPOT)'


def test_a_driving_vehicle_that_does_not_move_asks_for_the_operator() -> None:
    from datetime import UTC, datetime

    from amo_admin.model import Vehicle, _vehicle
    from amo_admin.ui import alerts, labels

    since = datetime(2026, 12, 15, 9, 0, tzinfo=UTC)
    stuck = Vehicle(1, 'PINKY-01', 'TO_DEST', 'CONNECTED', stuck_since=since)
    assert stuck.needs_attention
    assert '움직이지 않음' in alerts.reason(stuck)
    row = {'id': 1, 'stuckSince': '2026-12-15T09:00:00Z'}
    assert _vehicle(row).stuck_since == since
    assert _vehicle({'id': 2}).stuck_since is None
    assert 'VEHICLE_STUCK' in alerts.WARNINGS
    assert labels.event('VEHICLE_STUCK') == '움직이지 않음'
    assert labels.event_detail('for=47 lane=x_n_e near=PINKY-04 gap=0.25') == (
        '경과(초) 47 · 차로 x_n_e · 가까운 차 PINKY-04 · 거리(m) 0.25'
    )
