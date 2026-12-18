"""src/pinky_wall_parking_maneuver/test/test_speed_scale.py

속도 배율 시험

역할: lot_real 의 speed 인자가 1 이면 노드 파라미터가 지금과 같고 (속도 파라미터를 넣지 않음), 2 면 주행하는 모든 노드의
      속도 파라미터가 기본값의 두 배인지, 주행하지 않는 노드와 속도가 아닌 값은 그대로인지 확인.
실행: pytest (colcon test)
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
from pathlib import Path  # 지도 경로

# --- 외부 라이브러리 ---------------------------------------------------------------
import pytest  # 근사 비교

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.car_path import CarParams  # 경로 주행 기본값
from pinky_wall_parking_maneuver.lot_map import load_lot  # 지도
from pinky_wall_parking_maneuver.lot_real_args import real_nodes  # 노드 목록
from pinky_wall_parking_maneuver.search_params import DEFAULTS  # 탐색 기본값
from pinky_wall_parking_maneuver.speed_scale import KEYS, speed_params  # 시험 대상
from test_lot_real_args import CAM  # 실물 카메라 파일 (lead_min 계산)

LOT = load_lot(
    Path(__file__).parents[2] / 'pinky_wall_parking_sim/config/lot_v28_map.yaml'
)
ARG = {
    'rows': 'N,PAR,P',
    'park_type': 'front',
    'entry_gear': '1',
    'pick': '1',
    'lead_max': '0.49',
    'style': 'multi',
    'keep_lines': 'true',
    'tol_x': '',
    'line_margin': '0.006',
}  # lot_real.launch.py 인자 (줄 선택 룰 = 모든 노드)
SPEED = {'cruise_v', 'v_max', 'v_slow'}


def nodes_at(speed, park=None):
    """Return {node name: parameters} of lot_real with the speed arguments."""
    arg = ARG if speed is None else {**ARG, 'speed': speed}
    arg = arg if park is None else {**arg, 'park_speed': park}
    nodes, drive = real_nodes(LOT, arg, CAM, -2.2)
    return {**{name: p for _, name, p in nodes}, 'lot_drive': drive}


def test_speed_one_changes_nothing():
    assert nodes_at('1.0') == nodes_at(None) == nodes_at('')
    assert not any(SPEED & set(p) for p in nodes_at('1.0').values())


def test_speed_two_doubles_every_driving_node():
    base, fast = nodes_at(None), nodes_at('2.0')
    cp = CarParams()
    path = {'v_max': 2 * cp.v_max, 'v_slow': 2 * cp.v_slow}
    cruise = {'cruise_v': 2 * DEFAULTS['cruise_v']}
    want = {
        'slot_search': cruise,
        'slot_parallel': path,
        'perp_park': path,
        'lot_drive': {**cruise, **path},
        'perp_search_N': {},
        'perp_search_P': {},
    }
    assert set(fast) == set(want)
    for name, extra in want.items():
        assert {k: fast[name][k] for k in SPEED & set(fast[name])} == pytest.approx(
            extra
        )
        rest = {k: v for k, v in fast[name].items() if k not in SPEED}
        assert rest == base[name]  # 속도가 아닌 값은 그대로


def test_park_speed_changes_only_the_parking_nodes():
    assert nodes_at('2.0', '') == nodes_at('2.0', '2.0') == nodes_at('2.0')
    both, split = nodes_at('2.0'), nodes_at('2.0', '1.6')
    cp = CarParams()
    for name in ('slot_parallel', 'perp_park'):
        assert (split[name]['v_max'], split[name]['v_slow']) == pytest.approx(
            (1.6 * cp.v_max, 1.6 * cp.v_slow)
        )
    for name in set(both) - {'slot_parallel', 'perp_park'}:
        assert split[name] == both[name]  # 탐색·진입은 전체 배율 그대로
    slow = nodes_at(None, '1.0')  # speed 없음 + park 1 = 기본 동작
    assert slow == nodes_at(None)
    only = nodes_at('1.0', '1.6')  # 주차 주행만 빠르게
    assert 'cruise_v' not in only['slot_search'] and 'v_max' not in only['lot_drive']
    assert only['slot_parallel']['v_max'] == pytest.approx(1.6 * cp.v_max)


def test_every_key_is_a_default_and_bad_speed_fails():
    names = set(DEFAULTS) | set(vars(CarParams()))
    assert all(set(keys) <= names for keys in KEYS.values())
    assert speed_params('perp_search_node', 2.0) == {}
    with pytest.raises(ValueError):
        speed_params('slot_search_node', 0.0)
    with pytest.raises(ValueError):
        speed_params('slot_parallel_node', 2.0, -1.0)
