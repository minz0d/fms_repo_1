"""src/pinky_wall_parking_maneuver/test/test_slot_goal.py

탐색 -> 주차 노드로 넘기는 칸 정보 시험 (slot_goal)

역할: GoalSender 가 보낸 칸 (자세, 잰 크기, 물체 격자) 을 GoalInbox 가 같은 값으로 받는지 확인한다.
방법: 노드 대신 토픽 이름으로 발행을 구독 콜백에 바로 이어 주는 가짜 노드를 씀 (메시지는 실제 ROS 형식)
      - 크기 -> 물체 격자 -> goal 순서로 오고, goal 이 올 때 on_goal 이 (x, y, yaw) 와 header 시각으로 불림
      - 그 시각으로 sizes / occ 에서 같은 칸의 크기, 물체 격자를 찾음. 없으면 빈 목록 (없음과 구분)
      - 원통 이웃 차 토픽 (goal_cars) 은 없음 (12-13)
      - 최근 5 개 시각만 보관
실행: cd ~/pinky_wall_parking/src/pinky_wall_parking_maneuver && python3 -m pytest -q
        test/test_slot_goal.py
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import math  # 각도

# --- ROS 2 -------------------------------------------------------------------------
from builtin_interfaces.msg import Time  # header 시각

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.slot_goal import (
    GoalInbox,  # 시험 대상
    GoalSender,  # 시험 대상
)


class Wire:
    """Stand in for a node: publishing on a topic calls the subscriptions of that topic
    at once.
    """

    def __init__(self):
        self.subs, self.order = {}, []  # 토픽 -> 콜백, 보낸 순서

    def create_subscription(self, kind, name, call, depth):
        self.subs.setdefault(name, []).append(call)

    def create_publisher(self, kind, name, depth):
        wire = self

        class Pub:
            def publish(self, msg):
                wire.order.append(name)
                for call in wire.subs.get(name, []):
                    call(msg)

        return Pub()


def test_goal_arrives_with_its_size_and_cells():
    wire, got = Wire(), []
    box = GoalInbox(wire, lambda pose, t: got.append((pose, t)))
    sender = GoalSender(wire)
    occ = [(0.45, -0.15), (0.46, -0.15)]  # 물체 격자 중심
    sender.send(
        (0.677, -0.211, math.radians(-13.6)),
        (0.240, 0.117),
        Time(sec=12, nanosec=500),
        occ,
    )
    ((pose, t),) = got
    assert wire.order == [
        'slot_parallel/goal_size',
        'slot_parallel/goal_occ',
        'slot_parallel/goal',
    ]
    assert (
        abs(pose[0] - 0.677) < 1e-12
        and abs(pose[1] + 0.211) < 1e-12
        and abs(pose[2] - math.radians(-13.6)) < 1e-12
    )
    assert box.sizes[t] == (0.240, 0.117) and box.occ[t] == occ


def test_no_cells_is_an_empty_list_and_old_goals_are_dropped():
    wire, got = Wire(), []
    box = GoalInbox(wire, lambda pose, t: got.append(t))
    sender = GoalSender(wire)
    for k in range(7):
        sender.send((0.1 * k, 0.0, 0.0), (0.23, 0.12), Time(sec=k, nanosec=0))
    assert len(got) == 7 and box.occ[got[-1]] == []  # 물체 없음 = 빈 목록
    assert box.occ.get(123.0) is None  # 받은 적 없는 시각 = None (빈 목록과 구분)
    assert sorted(box.sizes) == got[-5:] and sorted(box.occ) == got[-5:]  # 최근 5 개
