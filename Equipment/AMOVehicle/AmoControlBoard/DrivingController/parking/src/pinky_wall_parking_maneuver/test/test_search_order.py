"""src/pinky_wall_parking_maneuver/test/test_search_order.py

탐색 센서 입력 (search_inputs) 시험

시험: 밀림 없는 입력 = 예전과 같은 호출·자세 / 영상은 그 찍힌 시각 자세 / 스캔이 늦어도 영상은 안 기다림
      (12-15 메인 PC 무선) / 영상 처리 중 받은 스캔은 그 장 뒤에 / 탐색이 끝나면 남은 스캔 버림.
      판단 주기는 test_search_timer.py
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import time  # 기다림
from types import SimpleNamespace as NS  # 가짜 메시지

# --- 외부 라이브러리 ---------------------------------------------------------------
import pytest  # 비교
from pinky_wall_parking_maneuver.search_inputs import SearchInputs  # 시험 대상

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver import search_inputs


def head(t):
    return NS(stamp=NS(sec=int(t), nanosec=round((t - int(t)) * 1e9)), frame_id='l')


def odom_msg(t, x):
    q = NS(x=0.0, y=0.0, z=0.0, w=1.0)
    return NS(header=head(t), pose=NS(pose=NS(position=NS(x=x, y=0.0), orientation=q)))


def msg(t):
    return NS(header=head(t))


class Core:
    """Records what the search got: ('scan', t, x) / ('image', t, x)."""

    def __init__(self):
        self.calls, self.scans, self.log, self.lines = [], 0, [], []
        self.during = None  # 영상 처리 중 다른 줄에서 일어나는 일

    def scan(self, pts, robot, sensor):
        self.calls.append(('scan', pts, round(robot[0], 6)))
        self.scans += 1

    def image(self, rgb, robot, now):
        self.calls.append(('image', rgb, round(robot[0], 6)))
        if self.during:
            self.during()
        return False


class Fake(SearchInputs):
    def __init__(self, period=0.2):
        self.p = {
            'image_period': period,
            'min_scans': 0,
            'laser_yaw_offset_deg': 0.0,
            'near_correction': False,
            'compressed': True,
        }
        self.phase, self.odom, self.start = 'CRUISE', None, (0.0, 0.0, 0.0)
        self.core, self.lidar, self.buf, self.bridge = Core(), (0.0, 0.0, 0.0), 0, 0
        self.records, self.t = [], 0.0
        self.setup_inputs()

    def now(self):
        return self.t

    def get_logger(self):
        return NS(info=lambda text: None)

    def publish_record(self, event, **extra):
        self.records.append((event, extra.get('img')))

    def set_phase(self, phase):
        self.phase = phase

    def fail(self, hit):
        pass


@pytest.fixture(autouse=True)
def plain(monkeypatch):
    """Scan points = the scan stamp, rgb = the image stamp (core sees which msg)."""
    monkeypatch.setattr(
        search_inputs, 'scan_points', lambda m, s, n: round(search_inputs.stamp(m), 3)
    )
    monkeypatch.setattr(
        search_inputs, 'to_rgb', lambda b, m, c, g: round(search_inputs.stamp(m), 3)
    )


def test_in_order_input_same_as_before():
    # 밀림 없음: 받자마자 처리, 자세 = 그 시각 odom, 영상 간격 = 받은 때 (예전과 같음)
    n = Fake()
    for i in range(1, 6):
        t = 1.0 + 0.125 * i
        n.t = t
        n.on_odom(odom_msg(t, 10 * t))
        n.on_scan(msg(t))
        n.on_image(msg(t))
    want = []
    for i in range(1, 6):
        t = round(1.0 + 0.125 * i, 3)
        want.append(('scan', t, pytest.approx(10 * t)))
        if i % 2:
            want.append(('image', t, pytest.approx(10 * t)))  # 0.25 s 마다
    assert n.core.calls == want
    assert not n.waiting


def test_image_uses_its_stamp_pose():
    n = Fake()
    n.on_odom(odom_msg(1.0, 0.0))
    n.on_odom(odom_msg(1.2, 2.0))
    n.on_image(msg(1.1))
    assert n.core.calls == [('image', 1.1, pytest.approx(1.0))]


def test_image_does_not_wait_for_late_scans():
    # 스캔·odom 이 영상보다 늦게 와도 (무선) 기다리지 않고 최신 odom 으로 (예전과 같음)
    n = Fake(period=1.0)
    n.on_odom(odom_msg(1.0, 0.0))
    n.on_odom(odom_msg(1.1, 1.0))
    t0 = time.monotonic()
    n.on_image(msg(1.5))
    assert time.monotonic() - t0 < 0.05
    assert n.core.calls == [('image', 1.5, pytest.approx(1.0))]


def test_scan_during_image_comes_after_it():
    n = Fake()
    n.on_odom(odom_msg(1.0, 0.0))
    n.core.during = lambda: n.on_scan(msg(1.05))  # 영상 처리 중 다른 줄에서 스캔
    n.on_image(msg(1.0))
    assert [c[:2] for c in n.core.calls] == [('image', 1.0), ('scan', 1.05)]
    assert not n.waiting


def test_scans_dropped_after_the_search_ends():
    n = Fake()
    n.on_odom(odom_msg(1.0, 0.0))
    n.core.during = lambda: (n.on_scan(msg(1.05)), n.set_phase('STOP'))
    n.on_image(msg(1.0))
    assert [c[0] for c in n.core.calls] == ['image']
    assert not n.waiting


def test_a_search_end_tells_what_came_in():
    # 실물 12-17: 영상 0 장으로 줄 끝까지 달린 탐색 -> 끝날 때 받은·쓴 입력 수를 한 줄 남김
    n, said = Fake(), []
    n.get_logger = lambda: NS(info=said.append)
    n.sender = NS(last=None)
    n.p['min_scans'] = 3
    n.take_skip()  # 탐색 시작
    n.on_odom(odom_msg(1.0, 0.0))
    n.on_scan(msg(1.0))
    for t in (1.1, 1.4):
        n.t = t
        n.on_image(msg(t))  # 쓴 스캔이 3 장이 안 돼 버려짐
    assert not said  # 탐색 중에는 조용함
    n.phase = 'END'
    n.on_odom(odom_msg(1.5, 0.0))
    n.on_odom(odom_msg(1.6, 0.0))
    want = 'search inputs: scans 1 (used 1), images 2 (used 0), lidar mount known'
    assert said == [want]
