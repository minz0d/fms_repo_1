"""src/pinky_wall_parking_maneuver/pinky_wall_parking_maneuver/slot_goal.py

탐색 노드 -> 주차 노드로 넘기는 칸 정보

역할: 탐색 노드 (slot_search_node) 가 찾은 칸을 주차 노드 (slot_parallel_node) 에 넘기는 토픽을 한곳에 모은다.
- 토픽 (모두 odom, 같은 header 시각. goal 을 마지막에 보냄. 앞 이름 = 받는 주차 노드, 기본 slot_parallel,
  직각은 perp_park):
    slot_parallel/goal_size (Vector3Stamped): 탐색이 잰 칸 길이 (x), 폭 (y),
        이웃 칸이 없는 칸 끝 (z, 비트: 1 = 뒤 (칸 방향 -), 2 = 앞 (+).
        0 = 앞뒤 모두 이웃 칸 있음 = 옛 녹화와 같은 뜻; 4 = 뒤, 8 = 앞 끝 너머를 덜 봄 (unseen,
        이웃 칸 있다고 보되 계획 실패 때 그 끝 상자 없이 다시 계획))
    slot_parallel/goal_occ  (PoseArray): 탐색 중 라이다로 본 물체 격자 중심 (모양 무관, 칸 둘레만). 없으면 빈 목록
    slot_parallel/goal      (PoseStamped): 칸 중심과 길이 방향
    perp_park/goal_fix      (PoseStamped, 직각만): 주차 주행 중 탐색이 가까이서 다시 잰 칸. 시각 = 그 칸의
        goal 시각 (다른 주차의 것은 버림). goal 과 달리 주차를 시작시키지 않음 (FIX, pose_msg / pose_of)
방법: GoalSender.send 가 세 메시지를 같은 시각으로 보내고, GoalInbox 가 시각별로 크기·물체 격자를 기억했다가 goal 이
      오면 on_goal (칸 자세, 시각) 을 부른다. 받는 쪽은 같은 시각의 sizes / occ 로 그 칸의 크기·이웃을 찾는다 (최근 5
      개 보관). 물체 격자를 함께 넘기므로 주차 노드는 멈춘 채 다시 관측하지 않고 바로 계획을 시작할 수 있다.
      (12-13: 예전 원통 이웃 차 중심 토픽은 없앰. 이웃은 물체 격자 하나로 정함)
실행: 라이브러리 (slot_search_node, slot_parallel_node 에서 호출)
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import math  # 방향 <-> 쿼터니언

# --- ROS 2 -------------------------------------------------------------------------
from geometry_msgs.msg import (
    Pose,  # 물체 격자 중심
    PoseArray,  # 물체 격자 목록
    PoseStamped,  # 칸 자세
    Vector3Stamped,  # 잰 칸 크기
)

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.pose_math import stamp  # 메시지 시각

TOPICS = (
    (Vector3Stamped, 'goal_size'),
    (PoseArray, 'goal_occ'),
    (PoseStamped, 'goal'),
)  # 보내는 순서, 앞에 받는 주차 노드 이름 (slot_parallel / perp_park)


def points_msg(header, pts):
    """Return a PoseArray (header) holding the 2D points pts."""
    arr = PoseArray(header=header)
    for x, y in pts:
        p = Pose()
        p.position.x, p.position.y = float(x), float(y)
        arr.poses.append(p)
    return arr


FIX = 'goal_fix'  # 다시 잰 칸 토픽 이름 (앞에 perp_park/)


def pose_msg(pose, now):
    """Return the PoseStamped (odom, time now) of slot pose (x, y, yaw)."""
    msg = PoseStamped()
    msg.header.frame_id, msg.header.stamp = 'odom', now
    msg.pose.position.x, msg.pose.position.y = float(pose[0]), float(pose[1])
    msg.pose.orientation.z, msg.pose.orientation.w = (
        math.sin(pose[2] / 2),
        math.cos(pose[2] / 2),
    )
    return msg


def pose_of(msg):
    """Return the slot pose (x, y, yaw) of a PoseStamped (pose_msg reversed)."""
    p, q = msg.pose.position, msg.pose.orientation
    yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
    return p.x, p.y, yaw


BITS = {-1: 1, 1: 2}  # 이웃 칸 없는 끝 -> goal_size z 비트
UNSEEN = {-1: 4, 1: 8}  # 끝 너머를 덜 본 끝 -> goal_size z 비트


def bits_of(ends, unseen=()):
    """Return the bit number of the slot ends with no neighbor slot (-1 / +1) and of
    the ends whose floor past the line end was not seen enough (unseen).
    """
    return sum(BITS[k] for k in ends) + sum(UNSEEN[k] for k in unseen)


def ends_of(bits):
    """Return the slot ends (-1 / +1) in the bit number bits (bits_of reversed)."""
    return tuple(k for k, b in BITS.items() if int(round(bits)) & b)


def unseen_of(bits):
    """Return the unseen slot ends (-1 / +1) in the bit number bits."""
    return tuple(k for k, b in UNSEEN.items() if int(round(bits)) & b)


def pack(pose, size, now, occ=(), ends=(), unseen=()):
    """Return (size, occ, goal) messages: slot pose (x, y, yaw), size (length, width),
    object cells, ends with no neighbor slot (-1 / +1), unseen ends; time now.
    """
    goal = pose_msg(pose, now)
    dims = Vector3Stamped(header=goal.header)  # goal 과 같은 시각
    dims.vector.x, dims.vector.y = float(size[0]), float(size[1])
    dims.vector.z = float(bits_of(ends, unseen))
    return dims, points_msg(goal.header, occ), goal


class GoalSender:
    """Publish a found slot (size, occupied cells, then pose) with one
    header time.
    """

    def __init__(self, node, to='slot_parallel'):
        self.last = None  # 마지막으로 넘긴 칸 (odom)
        self.pubs = [
            node.create_publisher(kind, f'{to}/{name}', 10) for kind, name in TOPICS
        ]

    def send(self, pose, size, now, occ=(), ends=(), unseen=()):
        # 넘긴 칸 (odom): 다시 시작하면 건너뜀 (search_inputs.take_skip)
        self.last = pose
        msgs = pack(pose, size, now, occ, ends, unseen)
        for pub, msg in zip(self.pubs, msgs, strict=False):
            pub.publish(msg)


class GoalInbox:
    """Keep sizes and occupied cells by header time; call on_goal(pose (x, y,
    yaw), time) when a goal arrives.
    """

    def __init__(self, node, on_goal, prefix='slot_parallel'):
        # 시각 -> (길이, 폭) / [(x, y), ...]
        self.sizes = {}
        self.ends = {}  # 시각 -> 이웃 칸 없는 끝 (-1, 1)
        self.unseen = {}  # 시각 -> 끝 너머를 덜 본 끝
        self.occ = {}
        self.on_goal = on_goal
        for (kind, name), call in zip(
            TOPICS,
            (self.on_size, self.on_occ, self.on_pose),
            strict=False,
        ):
            node.create_subscription(kind, f'{prefix}/{name}', call, 10)

    @staticmethod
    def keep(store, key, value):
        return {**dict(list(store.items())[-4:]), key: value}  # 최근 5 개

    def on_size(self, msg):
        t = stamp(msg)
        self.sizes = self.keep(self.sizes, t, (msg.vector.x, msg.vector.y))
        self.ends = self.keep(self.ends, t, ends_of(msg.vector.z))
        self.unseen = self.keep(self.unseen, t, unseen_of(msg.vector.z))

    def on_occ(self, msg):
        self.occ = self.keep(
            self.occ, stamp(msg), [(p.position.x, p.position.y) for p in msg.poses]
        )

    def on_pose(self, msg):
        self.on_goal(pose_of(msg), stamp(msg))
