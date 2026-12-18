"""src/pinky_wall_parking_maneuver/test/test_lot_real_args.py

실물 주차장 launch 노드 목록 시험 (ROS 없이)

확인: 1. rows 를 비우면 평행 탐색 + 평행 주차만, 칸 크기·탐색 거리는 지도 값 (시뮬과 같음), 실제 시계,
         탐색 노드는 핑키 압축 영상 + 카메라 파일
      2. 줄 선택 룰 (rows N,PAR,P) 이면 직각 줄마다 탐색 노드 + 직각 주차 + 평행 쪽, 모두 실제 시계,
         탐색 노드도 주차 진입 기어를 받음 (후면 = 넘기기 전 다시 재기, perp_near)
      3. 길과 안 맞는 줄 순서, 직각 줄인데 park_type 이 틀리면 launch 시작 때 오류
      4. decider / policy_file (학습 정책), line_model (선 칸 고르기 모델) 은 평행 탐색 노드에만 감
      5. 화살표 주행 스위치 (entry_back, arrows, center, peek, park): 끄면 예전과 같은 노드·값, 켜면 화살표 노드가
         실물 영상으로 뜨고 lot_drive 가 값을 받음, 줄 순서 검사도 center 를 봄 (시뮬과 같음), park 는
         쪽마다 직각 탐색 노드 + 주차 노드 + 표준 칸 크기
실행: python3 -m pytest src/pinky_wall_parking_maneuver/test/test_lot_real_args.py
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
from pathlib import Path  # 지도 경로

# --- 외부 라이브러리 ---------------------------------------------------------------
import pytest  # 오류 확인

# --- 시험 대상 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.lot_map import load_lot, search_span, slot_size, travel
from pinky_wall_parking_maneuver.lot_real_args import IMAGE_TOPIC, real_nodes

LOT_FILE = Path(__file__).parents[2] / 'pinky_wall_parking_sim/config/lot_v28_map.yaml'
LOT = load_lot(LOT_FILE)
ARG = {
    'rows': '',
    'park_type': 'front',
    'entry_gear': '1',
    'pick': '1',
    'lead_max': '0.49',
    'style': 'multi',
    'keep_lines': 'true',
    'tol_x': '',
    'line_margin': '0.006',
}  # lot_real.launch.py 기본 인자
CAM = str(
    Path(__file__).parents[2] / 'pinky_wall_parking_vision/config/camera_pinky1.yaml'
)
YAW = -2.2


def test_without_rows_only_the_parallel_row_runs_with_map_values():
    nodes, drive = real_nodes(LOT, ARG, CAM, YAW)
    assert [(exe, name) for exe, name, _ in nodes] == [
        ('slot_search_node', 'slot_search'),
        ('slot_parallel_node', 'slot_parallel'),
    ]
    search, park = nodes[0][2], nodes[1][2]
    row = LOT.rows['PAR']
    length, width = slot_size(row, travel(row, LOT.start[2]))
    assert (search['slot_length'], search['slot_width']) == pytest.approx(
        (length, width), abs=1e-4
    )
    assert search['max_dist'] == pytest.approx(
        search_span(row, LOT.start[2], 0.49), abs=1e-4
    )
    assert (search['compressed'], search['image_topic']) == (True, IMAGE_TOPIC)
    assert search['camera_file'] == CAM and 'camera_file' not in park
    assert search['approach_deg'] == 0.0  # 지도 길이 차선 옆에 세움 -> 안 기움
    assert search['pick'] == 1 and park['length'] == pytest.approx(length, abs=1e-4)
    assert (park['entry_gear'], park['keep_lines']) == (1, True)
    assert park['line_margin'] == pytest.approx(0.006)
    for p in (search, park, drive):  # 실물: 실제 시계, 실물 라이다 보정
        assert p['use_sim_time'] is False
        assert (p['laser_yaw_offset_deg'], p['near_correction']) == (YAW, True)
    assert drive['park_type'] == 'parallel' and drive['lead_max'] == 0.49


def test_the_row_rule_adds_the_perpendicular_nodes():
    nodes, drive = real_nodes(LOT, {**ARG, 'rows': 'N,PAR,P'}, CAM, YAW)
    assert [name for _, name, _ in nodes] == [
        'perp_search_N',
        'perp_search_P',
        'perp_park',
        'slot_search',
        'slot_parallel',
    ]
    by = {name: p for _, name, p in nodes}
    assert (by['perp_search_N']['slot_side'], by['perp_search_P']['slot_side']) == (
        -1,
        1,
    )  # 칸 쪽이 줄마다 다름
    for name in ('perp_search_N', 'perp_search_P', 'slot_search'):
        assert by[name]['camera_file'] == CAM and by[name]['compressed'] is True
    assert by['perp_park']['entry_gear'] == 1  # front
    assert by['perp_search_N']['entry_gear'] == 1  # 전면: 확정하면 바로 넘김
    rear, _ = real_nodes(LOT, {**ARG, 'rows': 'N,PAR,P', 'park_type': 'rear'}, CAM, YAW)
    gears = {n: p['entry_gear'] for _, n, p in rear if n.startswith('perp')}
    assert gears == {'perp_search_N': -1, 'perp_search_P': -1, 'perp_park': -1}
    assert all(p['use_sim_time'] is False for p in by.values())
    assert drive['park_type'] == 'front'


def test_bad_rows_fail_at_launch():
    with pytest.raises(ValueError):
        real_nodes(LOT, {**ARG, 'rows': 'P,PAR'}, CAM, YAW)  # 길 순서와 반대
    with pytest.raises(ValueError):
        real_nodes(LOT, {**ARG, 'rows': 'N,PAR', 'park_type': 'parallel'}, CAM, YAW)


def test_the_learned_decider_reaches_the_parallel_search_only():
    learn = {'decider': 'policy', 'policy_file': '/p.npz', 'line_model': '/m.onnx'}
    arg = {**ARG, 'rows': 'N,PAR,P', **learn}
    by = {name: p for _, name, p in real_nodes(LOT, arg, CAM, YAW)[0]}
    assert {k: by['slot_search'][k] for k in learn} == learn
    assert all('decider' not in p for n, p in by.items() if n != 'slot_search')
    assert all('line_model' not in p for n, p in by.items() if n != 'slot_search')
    off = {'decider': 'rule', 'policy_file': '', 'line_model': ''}
    rule = real_nodes(LOT, {**ARG, **off}, CAM, YAW)[0][0][2]
    assert rule['decider'] == 'rule' and not {'policy_file', 'line_model'} & set(rule)


def test_the_arrow_switches_off_keep_the_old_nodes():
    off = {'entry_back': '0.0', 'arrows': 'false', 'center': 'false'}
    for rows in ('', 'N,PAR,P'):
        old = real_nodes(LOT, {**ARG, 'rows': rows}, CAM, YAW)
        new = real_nodes(LOT, {**ARG, 'rows': rows, **off}, CAM, YAW)
        assert new == old and 'lot_arrow' not in [n for _, n, _ in new[0]]
        assert (new[1]['entry_back'], new[1]['arrow_fix'], new[1]['center']) == (
            0.0,
            False,
            False,
        )


def test_the_arrow_drive_runs_the_arrow_node_on_the_real_camera():
    on = {'rows': 'N,PAR,P,M', 'entry_back': '0.4', 'arrows': 'fix', 'center': 'true'}
    lot = load_lot(LOT_FILE, 0.4)
    nodes, drive = real_nodes(lot, {**ARG, **on}, CAM, YAW)
    by = {name: (exe, p) for exe, name, p in nodes}
    exe, arrow = by['lot_arrow']
    assert exe == 'lot_arrow_node' and arrow['use_sim_time'] is False
    assert (arrow['compressed'], arrow['image_topic']) == (True, IMAGE_TOPIC)
    assert arrow['camera_file'] == CAM
    assert (arrow['laser_yaw_offset_deg'], arrow['near_correction']) == (YAW, True)
    assert (drive['entry_back'], drive['arrow_fix'], drive['center']) == (
        0.4,
        True,
        True,
    )
    seen = real_nodes(lot, {**ARG, **on, 'arrows': 'true'}, CAM, YAW)
    assert 'lot_arrow' in [n for _, n, _ in seen[0]] and seen[1]['arrow_fix'] is False
    with pytest.raises(ValueError):  # 가운데 주행 없이는 U 턴 뒤 직각 줄 둘 = 오류
        real_nodes(lot, {**ARG, **on, 'center': 'false'}, CAM, YAW)


def test_the_free_arrow_lap_runs_the_arrow_node_without_rows():
    on = {'entry_back': '0.4', 'arrows': 'free'}
    nodes, drive = real_nodes(load_lot(LOT_FILE, 0.4), {**ARG, **on}, CAM, YAW)
    assert 'lot_arrow' in [n for _, n, _ in nodes]
    assert (drive['arrow_free'], drive['arrow_fix'], drive['center']) == (
        True,
        False,
        False,
    )
    assert drive['peek_reach'] == 0.0  # peek 안 켜면 엿보기 없음 (1 단계 그대로)
    assert 'line_polarity' not in {n: p for _, n, p in nodes}['lot_arrow']


def test_the_peek_switch_gives_the_view_edge_only_on_the_free_lap():
    on = {'entry_back': '0.4', 'arrows': 'free', 'peek': 'true'}
    _, drive = real_nodes(load_lot(LOT_FILE, 0.4), {**ARG, **on}, CAM, YAW)
    assert 0.17 < drive['peek_reach'] < 0.2  # 실물 카메라 far 0.355 에서 옆 끝 약 0.186
    nodes, _ = real_nodes(load_lot(LOT_FILE, 0.4), {**ARG, **on}, CAM, YAW)
    assert {n: p.get('line_polarity') for _, n, p in nodes}['lot_arrow'] == 'bright'
    _, fix = real_nodes(
        load_lot(LOT_FILE, 0.4), {**ARG, **on, 'arrows': 'fix'}, CAM, YAW
    )
    assert fix['peek_reach'] == 0.0


def test_the_park_switch_adds_a_search_node_per_side_and_the_parking_nodes():
    on = {'entry_back': '0.4', 'arrows': 'free', 'peek': 'true'}
    lot = load_lot(LOT_FILE, 0.4)
    nodes, drive = real_nodes(lot, {**ARG, **on}, CAM, YAW)
    assert drive['free_park'] == '' and 'perp_park' not in [n for _, n, _ in nodes]
    nodes, drive = real_nodes(lot, {**ARG, **on, 'park': 'true'}, CAM, YAW)
    by = {name: p for _, name, p in nodes}
    assert (
        by['perp_search_left']['slot_side'],
        by['perp_search_right']['slot_side'],
    ) == (
        -1,
        1,
    )
    assert {'perp_park', 'slot_search', 'slot_parallel', 'lot_arrow'} <= set(by)
    perp, par = by['perp_search_left'], by['slot_search']
    assert drive['free_park'] == 'front' and drive['park_slots'] == [
        perp['slot_width'],
        perp['slot_depth'],
        par['slot_length'],
        par['slot_width'],
    ]
    _, off = real_nodes(lot, {**ARG, **on, 'park': 'true', 'peek': 'false'}, CAM, YAW)
    assert off['free_park'] == ''  # 엿보기 없이는 주차 잇기 없음
