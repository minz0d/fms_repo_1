"""src/pinky_wall_parking_maneuver/test/test_lane_ref_occ.py

차선 기준 (LaneRef) 을 라이다 물체 점으로 확인·되돌리기 시험

역할: 선 옆 라이다 물체 점 (모양 무관: 핑키 라이다 원통, 종이 블럭) 의 과반이 선보다 로봇 쪽이면 그 선은 차선이 아님.
      - 처음 기준은 물체 밑의 선을 건너뜀, 연석·반사 조각에 잡힌 기준은 버리거나 진짜 차선으로 옮김
      - 안쪽 선은 여러 장 연속이고 기준 쪽 선보다 길 때만 기준을 옮김 (한 장, 짧은 선, 물체 밑 선은 안 옮김)
      - 차선을 못 본 거리 (unseen), 고른 차선이 융합·주행·줄 끝·기록 모두에 전달되는지, 보통 주행에서는 기준이 그대로인지
실행: cd ~/pinky_wall_parking/src/pinky_wall_parking_maneuver && python3 -m pytest -q
        test/test_lane_ref_occ.py
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import math  # 각도

# --- 시험 공용 -------------------------------------------------------------------------
from lane_ref_helpers import (
    CARS,  # 시험 장면
    CURB,  # 시험 장면
    DIVIDER,  # 시험 장면
    FP,  # 시험 장면
    GHOST,  # 시험 장면
    LANE,  # 시험 장면
    ROBOT,  # 시험 장면
    block,  # 시험 장면
    feed,  # 시험 장면
    puck,  # 시험 장면
    ready,  # 시험 장면
    seg,  # 시험 장면
)

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.lane_frame import frame  # 차선 쪽 선
from pinky_wall_parking_maneuver.lane_ref import LaneRef  # 시험 대상


def test_first_ref_skips_line_under_cars():
    ref = LaneRef(FP)
    out = feed(ref, [CURB], CARS)  # 연석 선만 보임 (차가 그 선보다 로봇 쪽)
    assert ref.ref is None and out == []  # 기준도 아니고 차선으로도 안 넘김
    assert feed(ref, [LANE, CURB], CARS) == [LANE, CURB]
    assert abs(ref.ref[2] - 0.100) < 1e-6


def test_ref_on_curb_dropped_and_picked_again():
    ref = LaneRef(FP)
    feed(ref, [CURB])  # 이웃을 아직 못 봄 -> 연석 선이 기준
    assert abs(ref.ref[2] - 0.230) < 1e-6
    notes = []
    for _ in range(2 * FP.ref_bad):
        ref.clean([LANE, CURB], ROBOT, CARS)
        notes.append(ref.note)
    assert any(n and 'dropped' in n for n in notes)
    assert abs(ref.ref[2] - 0.100) < 1e-6  # 진짜 차선으로 다시


def test_ref_on_reflection_moves_to_real_lane():
    ref = LaneRef(FP)
    feed(ref, [GHOST, CURB], CARS)  # 반사 조각 (0.47 m) 이 먼저 보여 기준
    assert abs(ref.ref[2] - 0.067) < 1e-6
    notes = []
    for _ in range(FP.ref_bad):
        out = ref.clean([GHOST, LANE, CURB], ROBOT, CARS)
        notes.append(ref.note)
    assert notes[-1] and 'moved' in notes[-1]  # 노드가 로그로 알림
    assert (
        abs(ref.ref[2] - 0.100) < 1e-6 and GHOST not in out
    )  # 차선으로 옮기고 반사는 뺌
    assert abs(frame(out, ROBOT, FP)[2] - 0.100) < 1e-6


def test_one_image_of_inner_line_does_not_move_ref():
    ref = ready()
    inner = (0.0, -0.140, 0.34, 0.80)  # 칸 안쪽 40 mm 긴 조각, 한 장만
    ref.clean([LANE, inner, CURB], ROBOT)
    ref.clean([LANE, CURB], ROBOT)
    assert abs(ref.ref[2] - 0.100) < 1e-6


def test_shorter_inner_line_never_moves_ref():
    ref = ready()
    inner = (0.0, -0.140, 0.34, 0.80)  # 0.46 m < 차선 0.69 m, 지도에 계속 남음
    feed(ref, [LANE, inner, CURB], n=10)
    assert abs(ref.ref[2] - 0.100) < 1e-6


def test_inner_line_under_car_does_not_move_ref():
    ref = ready()
    near = puck(0.45, -0.130) + puck(0.95, -0.130)  # 차선 가까이 선 이웃 (중심 30 mm)
    inner = (0.0, -0.155, 0.30, 1.10)  # 차선보다 길지만 이웃 너머 = 차 밑
    feed(ref, [LANE, inner, CURB], near, n=FP.ref_bad + 2)
    assert abs(ref.ref[2] - 0.100) < 1e-6


def test_unseen_distance():
    ref = ready()
    assert ref.unseen(ROBOT) == 0.0
    ref.clean([CURB], (ROBOT[0] + 0.10, 0.0, 0.0))  # 차선 없이 0.10 m
    assert abs(ref.unseen((ROBOT[0] + 0.10, 0.0, 0.0)) - 0.10) < 1e-6
    ref.clean([LANE, CURB], (ROBOT[0] + 0.12, 0.0, 0.0))  # 다시 봄
    assert ref.unseen((ROBOT[0] + 0.12, 0.0, 0.0)) == 0.0


def test_ref_reaches_every_user_of_the_lines():
    """The node hands the cleaned lines to fuse, LaneKeep, row_end and the record: all
    must use the kept lane.
    """
    from pinky_wall_parking_maneuver.lane_keep import LaneKeep
    from pinky_wall_parking_maneuver.search_record import lane_ends
    from pinky_wall_parking_maneuver.slot_fusion import fuse

    ref = ready()
    out = ref.clean([CURB, DIVIDER], ROBOT)  # 차선 안 보임: 예전 규칙이면 연석 선
    diag = {}
    fuse(out, ROBOT, FP, diag=diag)
    assert abs(diag['lane_p'][0][1] + 100) <= 1  # 칸 융합의 차선 y -100 mm
    keep = LaneKeep(0.03, 1.5, FP)
    keep.update(out, ROBOT)
    assert abs(keep.line[2] - (0.100 - keep.offset)) < 1e-6  # 선 기준 주행의 차선
    ends = lane_ends(out, ROBOT, FP)
    assert ends is not None and abs(ends[0][1] + 0.100) < 1e-3  # 기록의 차선


def test_normal_drive_past_row_keeps_ref_quiet():
    """Lane seen further each image with 2 mm / 0.5 deg noise and Pinky neighbors:
    reference set once, never changed.
    """
    ref, notes, x = LaneRef(FP), [], 0.2
    for k in range(120):  # 0.72 m, 30 mm/s, 0.2 s
        dy = 0.002 * math.sin(k * 1.3)  # 지도 선 잡음
        tilt = 0.5 * math.tan(math.radians(0.5 * math.sin(k * 0.7)))
        lane = seg((0.34, -0.100 + dy), (min(1.03, x + 0.44), -0.100 + dy + tilt))
        curb = seg((0.34, -0.230 + dy), (min(1.03, x + 0.44), -0.230 + dy))
        out = ref.clean([lane, curb, DIVIDER], (x, 0.0, 0.0), CARS)
        notes.append(ref.note)
        if k >= FP.ref_bad:
            e, n, t0, _ = frame(out, (x, 0.0, 0.0), FP)
            y_here = float((e * (e[0] * x) + n * t0)[1])  # 로봇 옆 차선 y
            assert (
                ref.ref is not None and abs(y_here + 0.100) < 0.008
            )  # 잡음 (2 + 5 mm) 안
            assert ref.unseen((x, 0.0, 0.0)) == 0.0
        x += 0.006
    assert not any(notes)


def test_far_object_is_not_judged_with_an_extended_line():
    """Real bag BC_A_f_2 (12-08): a short lane line 12 deg off must not be extended to a
    neighbor 0.35 m ahead.
    """
    short = seg(
        (0.34, -0.100), (0.60, -0.100 - 0.26 * math.tan(math.radians(12)))
    )  # 늘리면 이웃이 로봇 쪽 36 mm
    ref = LaneRef(FP)
    assert feed(ref, [short, DIVIDER], puck(0.95, -0.165)) == [
        short,
        DIVIDER,
    ]  # 보인 구간 옆에 물체 없음 -> 안 뺌
    assert ref.ref is not None


def test_paper_blocks_any_shape():
    blocks = block(0.36, 0.56, -0.110) + block(
        0.84, 1.02, -0.110
    )  # 블럭 앞면 = 차선에서 칸 쪽 10 mm
    ref = LaneRef(FP)
    assert (
        feed(ref, [CURB], blocks) == [] and ref.ref is None
    )  # 연석 선: 블럭이 로봇 쪽 120 mm
    assert feed(ref, [LANE, CURB], blocks) == [LANE, CURB]
    assert abs(ref.ref[2] - 0.100) < 1e-6


def test_block_slightly_over_the_lane_keeps_lane():
    over = block(0.36, 0.56, -0.090)  # 블럭이 차선을 10 mm 넘어 나옴
    ref = LaneRef(FP)
    feed(ref, [LANE, CURB], over, n=FP.ref_bad + 5)
    assert abs(ref.ref[2] - 0.100) < 1e-6 and ref.note is None
