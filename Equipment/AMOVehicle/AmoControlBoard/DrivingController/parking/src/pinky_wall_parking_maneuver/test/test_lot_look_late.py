"""src/pinky_wall_parking_maneuver/test/test_lot_look_late.py - 가까이서 칸 판단·칸 앞 탐색 단위 시험

역할: 차로 가운데 주행 (lot_center) 이 칸을 그 칸에 닿을 마지막 자리에서 판단하고, 평행 줄은 고른 칸 앞
      나눔 선보다 카메라 믿을 거리 (LEAD) 앞에서 탐색을 시작하는지 확인 (12-15 실물 arrowchk_see_x2_1:
      1.05 m 의 핑키에 라이다 1 장 -> B 를 빈 칸으로 보고 평행으로 붙음 -> 첫 꺾음 화살표 못 봄).
      - 가짜 라이다 = 칸 가운데가 NEAR m 보다 멀면 빈 칸, 가까우면 참 (멀리서는 맞는 빛이 적음)
      - 평행 A·B·C 다 참 -> 평행으로 안 붙고 차로 끝에서 U 턴 (예전 코드는 멀리서 빈 칸으로 보고 붙음)
      - C 만 빈 칸 -> 평행 탐색 시작 = C 앞 나눔 선 (x 0.60) + LEAD 근처 (예전 = 첫 나눔 선 x 1.08 앞)
      - 실물 launch 의 lead_min = 카메라 파일의 믿을 거리 (lot_real_args)
      - 보기 사이 움직인 거리가 격자와 달라도 마지막 닿는 자리를 건너뛰지 않음 (12-15 메인 PC 시험 실패)
실행: cd ~/pinky_wall_parking && python3 -m pytest -q
        src/pinky_wall_parking_maneuver/test/test_lot_look_late.py
"""

# --- 외부 라이브러리 ---------------------------------------------------------------
import numpy as np  # 거리
import pytest  # 여러 값
from lot_drive_helpers import CAM, LEAD, MAP, ODOM0, run  # 지도, odom, 주행

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.lot_drive import LotDrive  # 시험 대상
from pinky_wall_parking_maneuver.lot_look import slot_boxes  # 칸 자리
from pinky_wall_parking_maneuver.lot_map import load_lot  # 지도
from pinky_wall_parking_maneuver.lot_real_args import real_nodes  # 실물 launch 값
from test_lot_lower import lower, picks  # U 턴 뒤 차로까지 주행
from test_lot_real_args import ARG  # 실물 launch 기본 인자

LOT = load_lot(MAP, back=0.4)  # 입구 밖 0.4 m 출발 (x 2.10)
NEAR = 0.9  # 이보다 먼 칸은 가짜 라이다가 빈 칸으로 봄 (실물 1.05 m 에서 잘못 봄)


def drive(truth):
    """Return a LotDrive (rows PAR,P,M, center on) whose fake lidar shows the PAR
    slots in truth {slot: 'free' / 'taken'} truly only within NEAR, driven along the
    entry lane until it left the lane center.
    """
    d = LotDrive(LOT, 'front', 0.49, rows=('PAR', 'P', 'M'))

    def eye(name, yaw):
        boxes = dict(slot_boxes(LOT, name, yaw))
        if name != 'PAR' or d.pose is None:
            return {s: 'taken' for s in boxes}
        far = {
            s: np.hypot(*np.subtract(b[:2], d.pose[:2])) > NEAR
            for s, b in boxes.items()
        }
        return {s: 'free' if far[s] else truth[s] for s in boxes}

    d.use_center(eye, 0.01, LEAD)
    assert d.begin(ODOM0, 0.0)
    run(d, ODOM0, LOT.start, ('ENTER',), t_max=300.0, until=lambda d: d.lane is None)
    return d


def test_full_parallel_row_seen_near_is_not_joined():
    d = drive({'A': 'taken', 'B': 'taken', 'C': 'taken'})
    assert not any(r['event'] == 'row_pick' for r in d.records)
    assert d.state in ('PAR_FULL', 'UTURN')  # 차로 끝: 첫 꺾음 화살표 쪽 U 턴


def test_free_c_starts_the_search_before_c():
    d = drive({'A': 'taken', 'B': 'taken', 'C': 'free'})
    rec = next(r for r in d.records if r['event'] == 'row_pick')['decision']
    assert rec['choice'] == 'PAR' and 'slot C free' in rec['rule']
    enter = next(r for r in d.records if r['event'] == 'enter')
    assert enter['goal'][0] >= 0.60 + LEAD  # C 앞 나눔 선 (x 0.60) 보다 LEAD 앞
    assert enter['goal'][0] < 1.08  # 첫 나눔 선 (x 1.08) 앞이 아님 (예전 약 1.36)


def test_real_launch_gives_the_camera_trusted_range_as_lead_min():
    arg = {**ARG, 'rows': 'PAR,P,M', 'center': 'true', 'arrows': 'fix'}
    _, drive_p = real_nodes(LOT, arg, str(CAM / 'camera_pinky1.yaml'), -2.2)
    assert drive_p['lead_min'] == LEAD and 0.3 < LEAD < 0.4  # 실물 약 0.355 m


@pytest.mark.parametrize('cell', [0.004, 0.006, 0.0075, 0.0125])
def test_look_spacing_does_not_step_over_the_last_reach_point(cell):
    d, odom = lower({'P': {'P5': 'free'}})  # 12-15 메인 PC: 한 격자 앞만 보면 건너뜀
    d.cell = cell
    run(d, odom, LOT.start, ('TO_EXIT',), t_max=600.0, until=lambda d: d.lane is None)
    assert any('slot P5 free' in p['rule'] for p in picks(d))
