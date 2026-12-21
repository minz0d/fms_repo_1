"""src/pinky_wall_parking_maneuver/test/test_open_ends.py

이웃 칸이 없는 칸 끝 판정 (row_end.open_ends) 과 그 끝의 이웃 칸 상자 빼기 (line_boxes) 시험

역할: 선 지도 격자를 직접 칠해, 차선 쪽 선 (y -0.140, x 0.255 ~ 0.945,
      나눔 선 0.255 / 0.485 / 0.715 / 0.945) 줄에서 확인한다.
      - 첫 칸 (뒤 끝 = 선 시작) 은 뒤 끝 (-1) 만, 마지막 칸은 앞 끝 (+1) 만, 가운데 칸은 없음
      - 선 시작 너머를 못 봤으면 이웃 칸이 있다고 봄 (없음)
      - 칸 방향이 진행 방향과 반대여도 같은 끝 (칸 좌표) 을 냄
      - open_ends 에 든 끝은 line_boxes 가 상자를 만들지 않고 line_intrusion 이 침범으로 안 셈,
        goal_size z 비트로 오감
실행: cd ~/pinky_wall_parking && python3 -m pytest -q
        src/pinky_wall_parking_maneuver/test/test_open_ends.py
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import math  # 칸 방향
from dataclasses import replace  # 칸 파라미터 바꾸기

# --- ROS 2 -------------------------------------------------------------------------
from builtin_interfaces.msg import Time  # 메시지 시각

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.fusion_params import FusionParams  # 칸 규격
from pinky_wall_parking_maneuver.obstacles import ObsParams  # 차체 치수
from pinky_wall_parking_maneuver.row_end import open_ends  # 시험 대상
from pinky_wall_parking_maneuver.slot_goal import (
    GoalInbox,
    GoalSender,
    bits_of,
    ends_of,
)
from pinky_wall_parking_maneuver.slot_lines import (
    line_boxes,  # 시험 대상
    line_intrusion,  # 시험 대상
)
from pinky_wall_parking_maneuver.slot_parallel import Slot, SlotParams
from pinky_wall_parking_vision.line_map import LineMap  # 선 지도

FP, LANE_Y, X0, X1, L = FusionParams(), -0.140, 0.255, 0.945, 0.230
SLOT_Y = LANE_Y - 0.065  # 칸 중심 y (차선 쪽 선과 연석 사이)


def paint(seen_from):
    """Return a LineMap with floor seen 3 times from x seen_from to 1.2 and the lane
    line drawn from X0 to X1.
    """
    lm = LineMap()
    x0, _, y0, _ = lm.mp.bounds
    col = lambda x: int(round((x - x0) / lm.lp.res))  # noqa: E731
    row = lambda y: int(round((y - y0) / lm.lp.res))  # noqa: E731
    lm.seen[row(-0.30) : row(0.10), col(seen_from) : col(1.2)] = 3
    lm.hit[row(LANE_Y - 0.005) : row(LANE_Y + 0.005), col(X0) : col(X1)] = 3
    return lm


def ends(k, seen_from=0.0, yaw=0.0):
    """Return open_ends for slot k (0 = first from X0) with the robot at x 0.6."""
    lm = paint(seen_from)
    slot = (X0 + L * (k + 0.5), SLOT_Y, yaw)
    return open_ends(lm.lines(), (0.6, 0.0, 0.0), FP, lm, slot, L)


def test_first_slot_has_no_rear_neighbor():
    assert ends(0) == (-1,)


def test_middle_slot_has_both_neighbors():
    assert ends(1) == ()


def test_last_slot_has_no_front_neighbor():
    assert ends(2) == (1,)


def test_floor_before_row_not_seen_keeps_neighbor():
    assert ends(0, seen_from=0.24) == ()  # 선 시작 너머 15 mm 만 봄 (< tol_l)


def test_reversed_slot_yaw_gives_slot_frame_end():
    assert ends(0, yaw=math.pi) == (1,)  # 칸 방향 반대 = 칸 좌표 앞 (+1) 이 선 시작 쪽


def test_line_boxes_skip_open_end():
    slot = Slot(0.5, 0.0, 0.0)
    sp = SlotParams(length=L, keep_lines=True, line_margin=0.006)
    assert len(line_boxes(slot, sp)) == 2
    (box,) = line_boxes(slot, replace(sp, open_ends=(-1,)))
    assert box.cx > slot.cx  # 남은 상자 = 앞 (+x)


def test_line_intrusion_skips_open_end():
    op, slot = ObsParams(), Slot(0.5, 0.0, 0.0)
    sp = SlotParams(length=L)
    off = (op.body_x[0] + op.body_x[1]) / 2  # 차체 중심 (base 기준)
    for k in (-1, 1):  # 차체 중심 = 뒤 / 앞 나눔 선
        pose = slot.to_world((k * L / 2 - off, 0.0, 0.0))
        assert line_intrusion(pose, slot, sp, op) > 0.0
        assert line_intrusion(pose, slot, replace(sp, open_ends=(k,)), op) == 0.0
        assert line_intrusion(pose, slot, replace(sp, open_ends=(-k,)), op) > 0.0


def test_bits_round_trip():
    for e in ((), (-1,), (1,), (-1, 1)):
        assert ends_of(bits_of(e)) == e and ends_of(float(bits_of(e))) == e


class Wire:
    """Stand in for a node: a publish calls the subscriptions of that topic."""

    def __init__(self):
        self.subs = {}

    def create_subscription(self, kind, name, call, depth):
        self.subs.setdefault(name, []).append(call)

    def create_publisher(self, kind, name, depth):
        subs = self.subs

        class Pub:
            def publish(self, msg):
                for call in subs.get(name, []):
                    call(msg)

        return Pub()


def test_open_ends_travel_with_goal():
    wire, got = Wire(), []
    box = GoalInbox(wire, lambda pose, t: got.append(t))
    sender = GoalSender(wire)
    for k, e in enumerate(((), (-1,), (1,), (-1, 1))):
        sender.send((0.5, -0.2, 0.0), (0.23, 0.12), Time(sec=k), ends=e)
        assert box.ends[got[-1]] == e and box.sizes[got[-1]] == (0.23, 0.12)
