"""src/pinky_wall_parking_maneuver/test/test_lane_ref.py

처음 고른 차선 쪽 선 기준 (LaneRef) 과 줄 끝 연속 장 (Streak) 시험

역할: 12-07 실물 AB_C_f_1 실패 (이웃 핑키 옆 바닥 반사 조각이 차선보다 로봇에 가까워 차선으로 뽑히고, 그 한 장으로 줄 끝
      판정) 를 지도 선 목록으로 만들어 확인.
      - 고치기 전 규칙 (frame, 가장 가까운 선) 은 반사 조각을 고름 (문제 재현)
      - LaneRef: 처음 고른 차선 쪽 선보다 로봇 쪽으로 lane_band 넘게 들어온 나란한 조각 (반듯한 것, 기운 것) 은 뺌.
        진짜 차선, 칸 쪽 연석 선, 나눔 선 (수직) 은 그대로. 차선이 조금씩 옮겨 보이면 (odom 쏠림) 기준이 따라감
      - 기준 띠 안에서는 가장 긴 선을 차선으로 (12-09 이웃 블럭 밑면 조각이 띠 안에서 더 가까워 차선이 짧게 끝남)
      - Streak: 줄 끝 문장이 n 장 연속일 때만 넘김, 중간에 끊기면 처음부터
실행: cd ~/pinky_wall_parking/src/pinky_wall_parking_maneuver && python3 -m pytest -q
        test/test_lane_ref.py
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import math  # 각도

# --- 시험 공용 -------------------------------------------------------------------------
from lane_ref_helpers import (
    CURB,  # 시험 장면
    DIVIDER,  # 시험 장면
    FP,  # 시험 장면
    GHOST,  # 시험 장면
    LANE,  # 시험 장면
    ROBOT,  # 시험 장면
    TILTED,  # 시험 장면
    feed,  # 시험 장면
    ready,  # 시험 장면
    seg,  # 시험 장면
)

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.lane_frame import frame  # 차선 쪽 선
from pinky_wall_parking_maneuver.lane_ref import LaneRef  # 시험 대상
from pinky_wall_parking_maneuver.row_end import Streak  # 시험 대상


def test_old_rule_picks_reflection():
    e, n, t0, (s0, s1) = frame(
        [LANE, GHOST, CURB], ROBOT, FP
    )  # 가장 가까운 선 = 반사 조각
    assert abs(t0 - 0.067) < 1e-6 and abs(s1 - 0.81) < 1e-6


def test_first_images_keep_lines_and_set_ref_when_stable():
    ref = LaneRef(FP)
    for _ in range(FP.ref_bad - 1):
        assert (
            ref.clean([LANE, CURB], ROBOT) == [LANE, CURB] and ref.ref is None
        )  # 같은 선 3 장 전에는 기준 없음
    assert ref.clean([LANE, CURB], ROBOT) == [LANE, CURB]
    assert abs(ref.ref[2] - 0.100) < 1e-6


def test_wobbly_first_images_set_no_ref():
    """A first lane estimate turning 3 deg per image (like 2.5 -> 8.4 deg on 12-07) must
    not fix the reference.
    """
    ref = LaneRef(FP)
    for k in range(6):
        wob = seg(
            (0.34, -0.100), (0.84, -0.100 + 0.5 * math.tan(math.radians(3.0 * k)))
        )
        ref.clean([wob, CURB], ROBOT)
        assert ref.ref is None
    feed(ref, [LANE, CURB])  # 안정되면 정함
    assert abs(ref.ref[2] - 0.100) < 1e-6


def test_reflection_dropped_lane_kept():
    out = ready().clean([LANE, GHOST, CURB, DIVIDER], ROBOT)
    assert out == [LANE, CURB, DIVIDER]
    e, n, t0, (s0, s1) = frame(out, ROBOT, FP)
    assert abs(t0 - 0.100) < 1e-6 and abs(s1 - 1.03) < 1e-6


def test_tilted_reflection_dropped():
    out = ready().clean([LANE, TILTED, CURB], ROBOT)
    assert TILTED not in out and LANE in out
    assert abs(frame(out, ROBOT, FP)[3][1] - 1.03) < 1e-6


def test_lane_edge_inside_band_kept():
    edge = (0.0, -0.092, 0.40, 0.70)  # 차선 안쪽 가장자리 (8 mm, 띠 안)
    assert edge in ready().clean([LANE, edge, CURB], ROBOT)


def test_ref_follows_small_drift():
    ref = ready()
    moved = (0.0, -0.108, 0.34, 1.05)  # 8 mm 옮겨 보임
    ref.clean([moved, CURB], ROBOT)
    assert abs(ref.ref[2] - 0.102) < 1e-6  # 한 장에 2 mm 만
    for _ in range(5):
        ref.clean([moved, CURB], ROBOT)
    assert abs(ref.ref[2] - 0.108) < 1e-6  # 여러 장이면 다 따라감
    ghost = (0.0, -0.085, 0.34, 0.80)  # 새 기준에서 23 mm 로봇 쪽
    assert ghost not in ref.clean([moved, ghost, CURB], ROBOT)


def test_short_first_line_sets_no_ref():
    ref = LaneRef(FP)
    feed(ref, [(0.0, -0.100, 0.60, 0.80), CURB])  # 0.20 m (< ref_len 0.25)
    assert ref.ref is None


def test_lane_unseen_keeps_last_lane_not_curb():
    ref = ready()
    out = ref.clean([CURB, DIVIDER], ROBOT)  # 차선이 안 보이고 연석 선만
    e, n, t0, (s0, s1) = frame(out, ROBOT, FP)
    assert abs(t0 - 0.100) < 1e-6 and abs(s1 - 1.03) < 1e-6  # 마지막 차선 그대로
    assert (
        abs(frame([CURB, DIVIDER], ROBOT, FP)[2] - 0.230) < 1e-6
    )  # 예전 규칙 = 연석 선을 고름


def test_wobbly_image_turns_ref_slowly():
    ref = ready()
    wob = seg(
        (0.34, -0.100), (0.84, -0.100 + 0.5 * math.tan(math.radians(8.4)))
    )  # 8.4 deg 기운 차선 추정
    ref.clean([wob, CURB], ROBOT)
    turn = math.degrees(math.atan2(ref.ref[0][1], ref.ref[0][0]))
    assert abs(turn) <= FP.ref_deg + 1e-9  # 0.5 deg 만 돎
    out = ref.clean([LANE, CURB], ROBOT)  # 다음 장 진짜 차선
    assert LANE in out and abs(frame(out, ROBOT, FP)[2] - 0.100) < 0.003


def test_collision_sequence_stays_on_lane():
    """12-07 A·C -> B: lane seen, then wobbly tilted lane images, then no lane for a
    while, then only the curb line.
    """
    ref, robot = ready(), list(ROBOT)
    wob = seg((0.34, -0.100), (0.84, -0.100 + 0.5 * math.tan(math.radians(8.4))))
    seq = [[wob, CURB]] * 10 + [[CURB]] * 20 + [[CURB, DIVIDER]] * 10
    for lines in seq:
        out = ref.clean(lines, tuple(robot))
        e, n, t0, _ = frame(out, tuple(robot), FP)
        assert abs(t0 - float(n @ [robot[0], robot[1]]) - 0.100) < 0.03, (
            t0
        )  # 연석 (230 mm) 로 안 바뀜
        assert ref.unseen(tuple(robot)) < 0.30  # 노드 lane_lost 로 멈추지 않음
        robot[0] += 0.006  # 30 mm/s, 0.2 s


def test_in_band_line_preferred_over_nearer_curb_piece():
    ref = ready()
    far_lane = (0.0, -0.100, 0.90, 1.20)  # 차선은 앞쪽만 보임
    curb_here = (0.0, -0.230, 0.50, 0.70)  # 연석 선은 로봇 옆
    out = ref.clean([far_lane, curb_here], ROBOT)
    assert abs(frame(out, ROBOT, FP)[2] - 0.100) < 1e-6


def test_object_edge_in_band_does_not_cut_lane():
    """12-09 AC_B_r_near_1: a parked block's bottom edge 10 mm on the robot side of the
    lane (in the band, 0.21 m).
    """
    edge = (0.0, -0.090, 0.45, 0.66)  # 이웃 블럭 밑면 조각
    assert (
        abs(frame([LANE, edge, CURB], ROBOT, FP)[3][1] - 0.66) < 1e-6
    )  # 예전 규칙 = 조각을 골라 짧은 차선
    out = ready().clean([LANE, edge, CURB], ROBOT)
    assert (
        abs(frame(out, ROBOT, FP)[3][1] - 1.03) < 1e-6
    )  # 띠 안 가장 긴 선 = 차선 끝까지


def test_streak_needs_n_in_a_row():
    s = Streak(3)
    assert [s.update(v) for v in ('end', 'end', None, 'end', 'end', 'end')] == [
        None,
        None,
        None,
        None,
        None,
        'end',
    ]


def test_streak_one_is_immediate():
    assert Streak(1).update('end') == 'end'
