"""The road map loads from the map package or a file and draws in layers."""

import json

import pytest
from amode_map.export import to_dict

from amo_admin.road_map import load, parse
from amo_admin.ui.fleet_map import FleetMap
from amo_admin.ui.map_layers import LAYERS


def test_package_map_has_lanes_signals_and_stops() -> None:
    road = load()
    assert road.map_id == 'amode-g3'
    assert road.board == (2.44, 2.225)
    assert {s.id for s in road.signals} == {'TL-W', 'TL-N', 'TL-E'}
    assert {'S1', 'S2', 'S3', 'S4', 'DEPOT'} <= road.place_points().keys()
    ids = {lane.id for lane in road.lanes}
    assert all(set(lane.successors) <= ids for lane in road.lanes)


def test_map_file_gives_the_same_map(tmp_path) -> None:
    path = tmp_path / 'map.json'
    path.write_text(json.dumps(to_dict()), encoding='utf-8')
    assert load(path) == load()


def test_missing_required_key_is_an_error() -> None:
    doc = to_dict()
    del doc['lanelets']
    with pytest.raises(KeyError):
        parse(doc)


def test_layers_can_be_hidden(qtbot) -> None:
    view = FleetMap(load())
    qtbot.addWidget(view)
    assert set(view.layers) == set(LAYERS)
    view.set_layer('props', False)
    assert not view.layers['props'].isVisible()
    assert view.layers['road'].isVisible()
    signal_dots = [i for i in view.scene().items() if i.data(1)]
    assert {i.data(1) for i in signal_dots} == {'TL-W', 'TL-N', 'TL-E'}
