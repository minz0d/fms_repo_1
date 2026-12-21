"""Signal states in the snapshot, head lights and the signal panel."""

import copy
from datetime import UTC, datetime, timedelta

from samples import SNAPSHOT

from amo_admin import model
from amo_admin.road_map import load
from amo_admin.signal_state import head_lights

ROAD = load()
NOW = datetime(2026, 12, 10, 9, 0, tzinfo=UTC)


def signal(phase: str, age_s: float = 0.0, signal_id: str = 'SIG-SIM') -> dict:
    when = (NOW - timedelta(seconds=age_s)).isoformat().replace('+00:00', 'Z')
    return {'receivedAt': when, 'state': {
        'signalId': signal_id, 'phase': phase, 'mode': 'AUTO', 'remainingMs': 7000,
    }}  # fmt: skip


def snapshot(*signals) -> model.Snapshot:
    document = copy.deepcopy(SNAPSHOT)
    document['signals'] = list(signals)
    return model.parse(document, NOW)


def lights(snap: model.Snapshot) -> dict[str, str]:
    return head_lights(ROAD.head_phases(), snap.signals, NOW, 5.0)


def test_north_green_lights_only_the_north_head() -> None:
    assert lights(snapshot(signal('NORTH_GREEN'))) == {
        'TL-N': 'GREEN', 'TL-W': 'RED', 'TL-E': 'RED',
    }  # fmt: skip
    assert lights(snapshot(signal('EAST_YELLOW')))['TL-W'] == 'YELLOW'
    assert set(lights(snapshot(signal('ALL_RED'))).values()) == {'RED'}


def test_stale_missing_or_ambiguous_states_are_unknown() -> None:
    for snap in (
        snapshot(),
        snapshot(signal('NORTH_GREEN', age_s=30)),
        snapshot(signal('NORTH_GREEN'), signal('EAST_GREEN', signal_id='SIG-02')),
    ):
        assert set(lights(snap).values()) == {'UNKNOWN'}


def test_malformed_signal_rows_are_skipped() -> None:
    snap = snapshot({'state': 'x'}, {'receivedAt': 'bad', 'state': {'phase': 'X'}})
    assert snap.signals == ()


def test_window_shows_the_phase_and_colours_the_heads(qtbot) -> None:
    from test_window import FakeApi

    from amo_admin.ui.window import MainWindow

    api = FakeApi()
    win = MainWindow(api, ROAD)
    qtbot.addWidget(win)
    now = datetime.now(UTC)
    document = copy.deepcopy(SNAPSHOT)
    document['signals'] = [{
        'receivedAt': now.isoformat().replace('+00:00', 'Z'),
        'state': {'signalId': 'SIG-SIM', 'phase': 'NORTH_GREEN', 'remainingMs': 7000},
    }]  # fmt: skip
    api.snapshot.emit(model.parse(document, now))
    assert 'SIG-SIM · 북쪽 초록 · 7초 남음' in win.signals.controller.text()
    assert '초록' in win.signals.chips['TL-N'].text()
    assert '빨강' in win.signals.chips['TL-W'].text()
    dots = {i.data(1): i.brush().color().name() for i in win.map.scene().items()
            if i.data(1)}  # fmt: skip
    assert dots['TL-N'] == '#1a7f37' and dots['TL-E'] == '#cf222e'
