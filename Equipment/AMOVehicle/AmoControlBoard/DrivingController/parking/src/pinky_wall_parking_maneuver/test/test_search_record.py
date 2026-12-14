"""src/pinky_wall_parking_maneuver/test/test_search_record.py

탐색 판단 근거 기록 시험 (search_record)

역할: slot_search_node 가 slot_search/debug 로 내보내는 기록 (학습 데이터) 이 JSON 한 줄로 바뀌고 다시 읽으면 같은
      값인지, 고른 후보 번호·차선 쪽 선 양 끝·출처가 맞는지 확인한다. ROS 없이 실행됨
      - 후보 2 개 중 두 번째를 고르면 best = 1, 고른 게 없으면 None
      - 차선 쪽 선 (y = -0.14, x 0.1 ~ 0.6) 이 있으면 lane = 양 끝, 선이 없으면 None
      - NaN / inf 는 null (JSON 으로 읽을 수 있게), numpy 값도 숫자로
실행: cd ~/pinky_wall_parking/src/pinky_wall_parking_maneuver && python3 -m pytest -q
        test/test_search_record.py
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import json  # 다시 읽기

# --- 외부 라이브러리 ---------------------------------------------------------------
import numpy as np  # numpy 값

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.fusion_params import (
    FusedSlot,  # 칸 후보
    FusionParams,  # 칸 규격
)
from pinky_wall_parking_maneuver.search_record import (
    VERSION,  # 형식 번호
    record,  # 시험 대상
    to_json,  # 시험 대상
)

SRC = {'lane': 'cam', 'curb': 'cam', 'near': 'std', 'far': 'cam', 'check': 'cam+lidar'}
LANE = (0.0, -0.14, 0.1, 0.6)  # y = -0.14, x 0.1 ~ 0.6
CURB = (0.0, -0.29, 0.1, 0.6)  # 연석 선


def slot(x):
    return FusedSlot(x, -0.215, 0.0, 0.23, 0.125, 1, dict(SRC))


def roundtrip(rec):
    text = to_json(rec)
    assert '\n' not in text  # 한 줄
    return json.loads(text)


def test_record_roundtrip_and_best_index():
    a, b = slot(0.4), slot(0.7)
    rec = roundtrip(
        record(
            12.5,
            'image',
            'CRUISE',
            (0.2, -0.003, np.float64(0.01)),
            (0.03, -0.02),
            img=12.4,
            lines=[LANE, CURB],
            cands=[a, b],
            wrong_side=1,
            best=b,
            hits=3,
            spread=0.0042,
            diag={'reason': 'ok', 'cands': 2},
            occ=40,
            fp=FusionParams(),
        )
    )
    assert rec['v'] == VERSION and rec['event'] == 'image' and rec['phase'] == 'CRUISE'
    assert (
        rec['best'] == 1
        and rec['hits'] == 3
        and rec['spread'] == 0.0042
        and rec['wrong_side'] == 1
    )
    assert rec['cands'][1] == {
        'cx': 0.7,
        'cy': -0.215,
        'yaw': 0.0,
        'length': 0.23,
        'width': 0.125,
        'side': 1,
        'src': SRC,
    }
    assert rec['lane'] == [[0.1, -0.14], [0.6, -0.14]]  # 가까운 차선 쪽 선 (연석 아님)
    assert 'cars' not in rec and rec['occ'] == 40 and rec['pose'][2] == 0.01
    assert rec['diag'] == {'reason': 'ok', 'cands': '2'} and len(rec['lines']) == 2


def test_record_without_choice_or_lines():
    rec = roundtrip(record(1.0, 'CRUISE', 'CRUISE', (0.0, 0.0, 0.0), fp=FusionParams()))
    assert (
        rec['best'] is None
        and rec['lane'] is None
        and rec['cands'] == []
        and rec['goal'] is None
    )


def test_non_finite_becomes_null_and_goal_kept():
    goal = {'start': [0.909, -0.199], 'length': 0.23}
    rec = roundtrip(
        record(
            2.0,
            'DONE',
            'DONE',
            (0.5, float('nan'), float('inf')),
            goal=goal,
            end=None,
            spread=np.float32(0.003),
        )
    )
    assert (
        rec['pose'] == [0.5, None, None]
        and rec['goal'] == goal
        and abs(rec['spread'] - 0.003) < 1e-6
    )
