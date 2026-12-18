"""src/pinky_wall_parking_maneuver/test/test_lot_map.py - lot_map (주차장 지도) 단위 시험

역할: v28 지도 (sim config lot_v28_map.yaml + scene_lot_v28.yaml) 에서 평행 줄 계산이 도면과 맞는지 확인한다.
      - 출발 = 입구 화살표 꼬리 (1.70, 1.135), 방향 -x (입구 길 가운데, 장면 start 아님)
      - back 0.4 = 입구 화살표 꼬리 뒤 0.4 m (2.10, 1.135), 그 자리 (차체 포함) 는 장면의 덧붙인 검은 바닥 위
      - 진행 = -x (입구에서 왼쪽), 칸 = 진행 오른쪽, 칸 240 x 130 (선 가운데), 칸 A 중심 (0.960, 1.385)
      - 탐색 시작 = 첫 나눔 선 (x 1.08) lead 앞, 차선 쪽 선 (y 1.32) 에서 탐색 옆 거리 (LaneKeep.offset) 만큼
        로봇 쪽
      - 이웃 칸 없는 끝 = 첫 칸 A 는 뒤 (-1), 마지막 칸 C 는 앞 (+1), 가운데 칸 B 는 없음
      - 칸 수와 나눔 선 수가 안 맞는 지도는 읽을 때 오류
실행: cd ~/pinky_wall_parking && python3 -m pytest -q
        src/pinky_wall_parking_maneuver/test/test_lot_map.py
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import math  # 각도
from pathlib import Path  # 지도 파일

# --- 외부 라이브러리 ---------------------------------------------------------------
import pytest  # 오류 확인
import yaml  # 장면 읽기, 틀린 지도 만들기

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.lane_keep import LaneKeep  # 탐색 옆 거리
from pinky_wall_parking_maneuver.lot_map import (
    load_lot,  # 시험 대상
    open_ends,  # 시험 대상
    search_span,  # 시험 대상
    search_start,  # 시험 대상
    side,  # 시험 대상
    slot_center,  # 시험 대상
    slot_size,  # 시험 대상
    travel,  # 시험 대상
)

CONFIG = (
    Path(__file__).resolve().parents[2] / 'pinky_wall_parking_sim' / 'config'
)  # 장면·지도 폴더
MAP = CONFIG / 'lot_v28_map.yaml'


@pytest.fixture
def lot():
    return load_lot(MAP)


def test_start_is_the_entry_arrow(lot):
    assert lot.start[:2] == pytest.approx((1.70, 1.135))
    assert abs(abs(lot.start[2]) - math.pi) < 1e-9


def test_back_start_is_behind_the_entry_arrow_on_the_scene_floor():
    lot = load_lot(MAP, back=0.4)  # 입구 밖 0.4 m (화살표 보고 주행)
    assert lot.start == pytest.approx((2.10, 1.135, math.pi))
    scene = yaml.safe_load((CONFIG / lot.scene).read_text())
    (x0, x1), (y0, y1) = scene['floors'][0]['x'], scene['floors'][0]['y']
    assert x0 <= 1.8 and x1 >= lot.start[0] + 0.076  # 차체 뒤끝까지 검은 바닥
    assert y0 <= lot.start[1] - 0.055 and y1 >= lot.start[1] + 0.055


def test_parallel_row_follows_the_drawing(lot):
    row, yaw = lot.rows['PAR'], lot.start[2]
    u = travel(row, yaw)
    assert u == pytest.approx([-1.0, 0.0])  # 입구에서 왼쪽으로
    assert side(row, u) == 1  # 칸 = 진행 오른쪽 (slot_side 1)
    assert slot_size(row, u) == pytest.approx((0.24, 0.13))
    assert slot_center(row, yaw, 'A')[:2] == pytest.approx(
        (0.96, 1.385)
    )  # 입구 쪽 첫 칸
    assert slot_center(row, yaw, 'C')[:2] == pytest.approx((0.48, 1.385))
    assert search_span(row, yaw, 0.49) == pytest.approx(0.72 + 0.49)


def test_search_start_is_lead_before_the_first_divider(lot):
    row, yaw = lot.rows['PAR'], lot.start[2]
    off = LaneKeep(0.0, 0.0).offset
    x, y, a = search_start(row, yaw, off, 0.3)
    assert (x, y) == pytest.approx((1.08 + 0.3, 1.32 - off))
    assert abs(abs(a) - math.pi) < 1e-9


def test_open_ends_are_the_row_ends(lot):
    row = lot.rows['PAR']
    assert [open_ends(row, k) for k in 'ABC'] == [(-1,), (), (1,)]


def test_divider_count_must_match_slots(tmp_path):
    spec = yaml.safe_load(MAP.read_text())
    spec['rows']['PAR']['slots'] = ['A', 'B']  # 나눔 선 4 개, 칸 2 개
    spec['scene'] = str(CONFIG / spec['scene'])
    bad = tmp_path / 'bad_map.yaml'
    bad.write_text(yaml.safe_dump(spec))
    with pytest.raises(ValueError):
        load_lot(bad)
