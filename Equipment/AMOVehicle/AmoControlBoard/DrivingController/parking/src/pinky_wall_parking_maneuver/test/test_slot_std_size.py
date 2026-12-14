"""src/pinky_wall_parking_maneuver/test/test_slot_std_size.py - 표준 크기 칸 시험

역할: 표준 크기 방식 (size_free 꺼짐) 에서 칸 크기는 늘 받은 표준값 (FusionParams length / width) 이고,
      칸 위치만 본 선이 정하는지 확인 (12-13 실물 서브 칸 A: 연석 선을 약 10 mm 좁게 재 폭 119.6 ->
      주차 계획 실패).
      - 연석 선을 10 mm 좁게 잼 + 나눔 선 간격 10 mm 짧음: 폭·길이 = 표준, 칸 중심 1 mm 안
        (옆 = 차선 + 표준 폭 / 2, 앞뒤 = 나눔 선 두 개 가운데), 잰 연석 폭은 src 에 기록
      - 연석 선을 못 봄: 폭 = 표준, src = std
      - size_free 켬: 잰 값 그대로 (나눔 선 간격 220, 연석 130; 바뀌지 않음)
실행: cd ~/pinky_wall_parking && python3 -m pytest -q
        src/pinky_wall_parking_maneuver/test/test_slot_std_size.py
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
from dataclasses import replace  # 설정값 바꾼 사본

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.slot_fusion import fuse  # 시험 대상
from slot_fusion_helpers import (
    CARS,
    FP,
    LANE,
    ROT,
    cells,
    div,
    err,
    run,
    seg,
    to_map,
)

NARROW = seg((0.255, -0.25), (0.945, -0.25))  # 10 mm 좁게 잰 연석 선
WIDE = seg((0.255, -0.27), (0.945, -0.27))  # 10 mm 넓게 잰 연석 선
SHORT = [div(0.490), div(0.710)]  # 빈 칸 가운데 그대로, 간격 220 (표준 230)


def test_measured_narrow_slot_keeps_standard_size_and_seen_position():
    f = run([LANE, NARROW, *SHORT])[0]
    assert abs(f.width - FP.width) < 1e-9 and abs(f.length - FP.length) < 1e-9
    assert err(f)[0] < 0.001  # 옆 = 차선 + 표준 폭 / 2, 앞뒤 = 나눔 선 가운데
    assert f.src['curb'] == 'std (cam 0.1100)' and f.src['near'] == 'cam'


def test_unseen_curb_is_standard():
    f = run([LANE, *SHORT])[0]
    assert abs(f.width - FP.width) < 1e-9 and f.src['curb'] == 'std'


def test_size_free_still_uses_measured_size():
    fp = replace(FP, size_free=True)
    robot = to_map((0.3, 0.0)) + (ROT,)
    f = fuse([LANE, WIDE, *SHORT], robot, fp, occ=cells(CARS))[0]
    assert abs(f.width - 0.130) < 1e-6 and abs(f.length - 0.220) < 1e-6
