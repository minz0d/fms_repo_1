"""src/pinky_wall_parking_maneuver/test/test_perp_refine.py

직각 칸을 확정한 뒤 가까이서 다시 재기 시험 (PerpSearchCore.refine, perp_track, slot_goal 의 goal_fix)

역할: 12-14 실물 N2 (먼 선으로 확정한 칸이 9 ~ 14 mm 멀게 재져 옆 선을 밟음) 의 고침을 확인한다.
      1. refine: 그 한 장에서 믿을 거리 안에 본 선 (LineMap.shot_lines) 만으로 확정한 칸의 두 나눔 선을 다시 재어
         칸 중심 x 를 고침, 깊이·방향은 그대로. 선마다 가장 가까이서 본 장의 값을 지킴 (더 멀리서 본 뒤 장이 못
         바꿈). 하나만 보이면 그 선에서 칸 폭, 폭 허용 값 밖의 선·못 봄 = None
      2. 다시 잰 칸 메시지 (pose_msg / pose_of) 는 자세와 시각을 그대로 옮김
      3. 탐색 노드 쪽 (perp_track): 넘긴 뒤 (DONE + sent) 에만 다시 재어 goal_fix 로 보내고 (시각 = goal 시각,
         odom), 그 전·주차가 끝난 뒤에는 탐색의 영상 처리 그대로 (ROS 메시지가 없으면 3 은 건너뜀)
실행: cd ~/pinky_wall_parking/src/pinky_wall_parking_maneuver && python3 -m pytest -q
        test/test_perp_refine.py
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import math  # 각도
from types import SimpleNamespace as NS  # 가짜 후보, 메시지

# --- 외부 라이브러리 ---------------------------------------------------------------
import pytest  # 근사 비교
from builtin_interfaces.msg import Time  # goal 시각
from pinky_wall_parking_maneuver.fusion_params import FusionParams  # 허용 값
from pinky_wall_parking_maneuver.obstacles import ObsParams  # 내 차체
from pinky_wall_parking_maneuver.search_params import DEFAULTS  # 탐색 파라미터
from pinky_wall_parking_maneuver.slot_goal import pose_msg, pose_of  # 시험 대상
from test_perp_search import DEPTH, Q0, W, across  # 같은 시험 줄 (오른쪽 칸)

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver import perp_search_core as psc  # 시험 대상

FAR = (0.512, 0.662)  # 멀리서 확정한 칸의 두 나눔 선 (12 mm 멀게 잰 값)
CY = -(Q0 + DEPTH / 2)  # 칸 중심 깊이 (오른쪽 칸)


def core_with(near, ahead=0.2):
    """Return a PerpSearchCore that confirmed the slot between the FAR dividers; its
    next image shows the lines near (ahead m in front) within the sure range.
    """
    p = {**DEFAULTS, 'camera_file': '', 'slot_side': 1}
    core = psc.PerpSearchCore(p, FusionParams(), ObsParams(), (DEPTH, W))
    core.hits = [
        NS(cx=sum(FAR) / 2, cy=CY, yaw=-math.pi / 2, x0=FAR[0], x1=FAR[1])
    ] * DEFAULTS['confirm_k']
    core.map.add = lambda *a: None
    core.map.lines = lambda sure=False: [across(x) for x in FAR]  # 쌓인 지도 = 먼 값
    see(core, near, ahead)
    return core


def see(core, near, ahead):
    """Make the next image of core show the lines near, ahead m in front."""
    core.map.shot_lines = lambda: [(across(x), ahead) for x in near]


def test_both_dividers_seen_close_move_the_slot_center():
    core = core_with((0.5, 0.65))
    cx, cy, yaw = core.refine(None, (0.3, 0.0, 0.0))
    assert cx == pytest.approx(0.575) and core.last['near'] == [0.5, 0.65]
    assert (cy, yaw) == pytest.approx(core.goal()[0][1:])  # 깊이·방향은 그대로


def test_one_divider_seen_close_gives_the_slot_by_its_width():
    assert core_with((0.5,)).refine(None, (0.3, 0.0, 0.0))[0] == pytest.approx(0.575)
    assert core_with((0.652,)).refine(None, (0.3, 0.0, 0.0))[0] == pytest.approx(0.577)


def test_each_divider_keeps_the_value_of_the_closest_view():
    core = core_with((0.506, 0.656), ahead=0.33)  # 믿을 거리 끝에서 본 값
    assert core.refine(None, (0.3, 0.0, 0.0))[0] == pytest.approx(0.581)
    see(core, (0.5,), 0.18)  # 한 선만 더 가까이서 봄
    assert core.refine(None, (0.3, 0.0, 0.0))[0] == pytest.approx(0.578)
    see(core, (0.508, 0.65), 0.25)  # 첫 선은 더 멀리 (그대로), 둘째 선은 더 가까이
    assert core.refine(None, (0.3, 0.0, 0.0))[0] == pytest.approx(0.575)
    assert core.last == {'near': [0.5, 0.65], 'ahead': [0.18, 0.25]}
    see(core, (), 0.2)  # 안 보이는 장 = 지킨 값 그대로
    assert core.refine(None, (0.3, 0.0, 0.0))[0] == pytest.approx(0.575)


def test_no_close_view_of_the_slot_dividers_gives_none():
    tol = FusionParams().tol_w
    assert core_with(()).refine(None, (0.3, 0.0, 0.0)) is None  # 아직 가까이서 못 봄
    odd = (FAR[0] - tol - 0.005, FAR[1] + tol + 0.005)  # 다른 칸의 선
    core = core_with(odd)
    assert (
        core.refine(None, (0.3, 0.0, 0.0)) is None and core.last['near'] == [None] * 2
    )


def test_fix_message_carries_the_pose_and_the_goal_time():
    msg = pose_msg((0.78, 0.87, math.radians(-88.7)), Time(sec=12, nanosec=500))
    assert pose_of(msg) == pytest.approx((0.78, 0.87, math.radians(-88.7)))
    assert (msg.header.stamp.sec, msg.header.stamp.nanosec) == (12, 500)
    assert msg.header.frame_id == 'odom'


def tracker(fix):
    """Return a fake search node with the PerpTrack mixin: core.refine gives fix
    (search frame), the search start = odom (1, 2, 90 deg).
    """
    pytest.importorskip('std_msgs')
    from pinky_wall_parking_maneuver.perp_track import PerpTrack

    class Base:
        def on_image(self, msg):
            self.searched.append(msg)

    class Node(PerpTrack, Base):
        phase, searched, sent_msgs, records = 'CRUISE', [], [], []
        start, core = (1.0, 2.0, math.pi / 2), NS(refine=lambda rgb, robot: fix)

        def create_publisher(self, kind, name, depth):
            assert name == 'perp_park/goal_fix'
            return NS(publish=self.sent_msgs.append)

        def create_subscription(self, kind, name, call, depth):
            assert name == 'perp_park/state'

        def shot(self, msg):
            return ('rgb', (0.0, 0.0, 0.0)) if msg.data else None

        def publish_record(self, event, **extra):
            self.records.append((event, extra['fix']))

    node = Node()
    node.searched, node.sent_msgs, node.records = [], [], []
    node.track_park('perp_park')
    return node


def image(ok=True):
    return NS(data=ok, header=NS(stamp=NS(sec=3, nanosec=0)))


def test_the_search_node_measures_again_only_after_the_handoff():
    node = tracker((0.5, -0.2, -math.pi / 2))
    node.on_image(image())  # 탐색 중: 탐색의 영상 처리
    node.phase = 'DONE'
    node.on_image(image())  # 확정했지만 아직 안 넘김
    assert len(node.searched) == 2 and not node.sent_msgs
    node.sent = Time(sec=7, nanosec=9)  # 넘김 (handoff)
    node.on_image(image())
    node.on_image(image(ok=False))  # 영상 간격 안 = 건너뜀
    (msg,) = node.sent_msgs
    assert pose_of(msg) == pytest.approx((1.2, 2.5, 0.0))  # 출발 기준 -> odom
    assert (msg.header.stamp.sec, msg.header.stamp.nanosec) == (7, 9)
    assert node.records == [('refine', [1.2, 2.5, 0.0])]
    node.on_park(NS(data='DRIVE'))
    assert node.sent is not None
    node.on_park(NS(data='DONE'))  # 주차 끝 = 다시 재기 끝
    node.on_image(image())
    assert node.sent is None and len(node.sent_msgs) == 1 and len(node.searched) == 3


def test_nothing_is_sent_while_the_dividers_are_not_seen_close():
    node = tracker(None)
    node.phase, node.sent = 'DONE', Time(sec=7, nanosec=9)
    node.on_image(image())
    assert not node.sent_msgs and node.records == [('refine', None)]
