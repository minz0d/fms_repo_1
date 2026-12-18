"""src/pinky_wall_parking_maneuver/test/test_perp_near.py

후면 직각 주차: 넘기기 전에 가까이서 다시 재기 시험 (perp_near, ROS 없이)

확인: 1. 화면 판정 (in_view): 실물 카메라 파일로 앞 0.2 m 옆 80 mm 는 보이고, 0.14 m 는 화면 아래 밖
      2. 전면 (entry_gear +1) 은 확정하면 바로 넘김 (예전과 같음)
      3. 후면은 NEAR 단계: 앞 나눔 선 입구 끝이 보이는 동안 영상마다 다시 재고, 화면 밖이 되면 그때까지
         다시 잰 칸 (가장 가까이 본 값) 으로 넘김. 못 봤으면 확정 칸 (fix 없음)
      4. 지도 길 끝 (near_stop) 은 NEAR 일 때만 지금 칸으로 넘김, NEAR 가 아닌 영상은 예전 길 (탐색)
실행: python3 -m pytest src/pinky_wall_parking_maneuver/test/test_perp_near.py
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import threading  # 노드 잠금 흉내
from pathlib import Path  # 카메라 파일
from types import SimpleNamespace  # 가짜 확정 후보

# --- 외부 라이브러리 ---------------------------------------------------------------
import pytest  # 고정 자료

# --- 시험 대상 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.perp_near import PerpNear, in_view
from pinky_wall_parking_vision.line_map import LineMap

CAM = Path(__file__).parents[2] / 'pinky_wall_parking_vision/config/camera_pinky1.yaml'
END = (0.40, 0.08)  # 앞 나눔 선 입구 끝 (탐색 기준, 칸은 왼쪽 = side -1)


@pytest.fixture(scope='module')
def line_map():
    return LineMap.with_camera(str(CAM), 0.005)


def image(x):
    """Return a fake image message taken with the robot at search-frame x."""
    t = SimpleNamespace(sec=0, nanosec=0)
    return SimpleNamespace(x=x, header=SimpleNamespace(stamp=t))


class Base:
    def on_image(self, msg):
        self.calls.append(('search', msg.x))


class Node(PerpNear, Base):
    """PerpSearchNode stand-in: robot x per image, refine values per image."""

    def __init__(self, line_map, gear, fixes):
        self.p = {'entry_gear': gear, 'slot_side': -1}
        self.phase, self.lock = 'STOP', threading.Lock()
        self.calls, self.fixes = [], fixes  # 부른 것, 영상마다 다시 잰 값
        hit = SimpleNamespace(x1=END[0], q0=END[1])
        self.core = SimpleNamespace(hits=[hit], map=line_map, refine=self.refine)

    def refine(self, rgb, robot):
        return self.fixes.pop(0)

    def shot(self, msg):
        return 'rgb', (msg.x, 0.0, 0.0)  # 로봇 자세 (탐색 기준, 진행 +x)

    def set_phase(self, phase, **extra):
        self.phase = phase

    def publish_record(self, event, img=None, **extra):
        self.calls.append((event, extra['seen']))

    def handoff(self, fix=None):
        self.calls.append(('handoff', fix))
        self.phase = 'DONE'


def test_view_of_the_real_camera(line_map):
    cam, lp = line_map.cam, line_map.lp
    assert in_view(cam, lp, (0.0, 0.0, 0.0), (0.20, 0.08))
    assert not in_view(cam, lp, (0.0, 0.0, 0.0), (0.14, 0.08))  # 화면 아래 밖
    assert not in_view(cam, lp, (0.25, 0.0, 0.0), (0.20, 0.08))  # 지나침
    assert not in_view(cam, lp, (0.0, 0.0, 0.0), (0.20, 0.30))  # 옆 밖


def test_front_hands_over_at_once(line_map):
    n = Node(line_map, 1, [])
    n.confirmed()
    assert n.calls == [('handoff', None)] and n.phase == 'DONE'


def test_rear_measures_again_until_the_divider_leaves_the_view(line_map):
    fixes = [None, (0.31, 0.2, 1.5), (0.32, 0.2, 1.5), None]  # 마지막 장은 못 봄
    n = Node(line_map, -1, fixes)
    n.confirmed()
    assert n.phase == 'NEAR' and n.calls == []
    for x in (0.0, 0.1, 0.18, 0.28):  # 0.28: 끝이 앞 0.12 m = 화면 밖
        n.on_image(image(x))
    assert n.calls == [
        ('near', True),
        ('near', True),
        ('near', True),
        ('near', False),
        ('handoff', (0.32, 0.2, 1.5)),  # 가장 최근에 다시 잰 칸 (가까운 값)
    ]
    n.on_image(image(0.3))  # 넘긴 뒤 = 예전 길 (perp_track / 탐색)
    assert n.calls[-1] == ('search', 0.3)


def test_rear_without_a_close_view_hands_over_the_confirmed_slot(line_map):
    n = Node(line_map, -1, [None, None])
    n.confirmed()
    n.on_image(image(0.0))
    n.on_image(image(0.3))
    assert n.calls[-1] == ('handoff', None)


def test_road_end_hands_over_only_while_near(line_map):
    n = Node(line_map, -1, [(0.31, 0.2, 1.5)])
    n.near_stop()  # 아직 STOP (확정 전 처리) = 아무것도 안 함
    assert n.calls == []
    n.confirmed()
    n.on_image(image(0.0))
    n.near_stop()
    assert n.calls[-1] == ('handoff', (0.31, 0.2, 1.5)) and n.phase == 'DONE'
