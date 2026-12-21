"""src/pinky_wall_parking_maneuver/test/test_size_free.py

slot_fusion size_free (표준 칸 크기 없이) 단위 시험

역할: 표준 (240 x 130) 과 다른 칸 (길이 250, 폭 148 mm, 실물 판 손 측정과 비슷) 을 size_free 로 찾을 때 잰 크기를 그대로
      쓰는지, 네 변 중 하나라도 안 보이면 칸으로 잡지 않는지 확인.
방법: test_slot_fusion 과 같은 장면 좌표 (20 deg 회전 + (0.3, -0.1) 이동) 에 선을 직접 만든다.
      - 네 변 모두 보임: 중심 1 mm, 길이 250, 폭 148 mm (잰 값), 출처 near / far / curb = cam
      - 표준 방식: 연석 선이 표준 폭 허용 범위 (표준 +- tol_w) 밖이면 표준 폭으로 채움 (curb std) -> size_free 와 다름
      - 나눔 선 하나만: 후보 없음 (표준 방식은 선 하나 + 표준 길이로 칸을 만듦)
      - 연석 선 없음: 후보 없음, diag 이유 no curb line
      - 선 없이 라이다 앞뒤 물체만: 후보 없음 (표준 방식도 라이다 빈 공간 칸 안 씀, 12-13 원통 규칙 없앰)
      - 나눔 선 간격 150 mm (로봇 x 1.5 = 177 미만): 후보 없음. 320 mm (로봇 x 2.5 = 295 넘고, 둘로 나누면 160
        = 하한 미만):
        후보 없음. 400 mm: 칸 두 개 (200 mm) 로 나눔
      - 연석 선이 차선 쪽 선에서 100 mm (하한 120 미만, 칸 안 가짜 선): 그 선은 연석이 아님 -> 더 먼 148 mm 선을 연석으로
      - 칸 두 개 건넌 나눔 선 두 개 (간격 500, 가운데 선은 안 보임, 앞 칸에 이웃): 둘로 나눠 빈 칸 = 앞 cam, 뒤 pitch
        (실물 r1: 칸 A 앞 선과 칸 B·C 사이 선만 보임)
      - DividerMemory: 앞 나눔 선만 두 번 본 뒤 지도에서 사라지고 뒤 나눔 선만 보여도 칸을 찾음. 한 번만 본 선은 안 씀.
        연석 선이 사라진 영상에서는 전에 잰 폭을 씀
실행: cd ~/pinky_wall_parking && python3 -m pytest -q
        src/pinky_wall_parking_maneuver/test/test_size_free.py
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import math  # 각도

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.divider_memory import DividerMemory  # 본 나눔 선 기억
from pinky_wall_parking_maneuver.fusion_params import FusionParams  # size_free
from pinky_wall_parking_maneuver.slot_fusion import fuse  # 시험 대상

ROT, OFF = math.radians(20), (0.3, -0.1)  # 장면 -> 지도
LEN, WID, LANE_Y = 0.250, 0.148, -0.14  # 칸 (표준과 다름), 차선 쪽 선
X0 = 0.475  # 빈 칸 앞 나눔 선 (장면 x)
CARS = [
    (X0 - 0.13, LANE_Y - WID / 2),
    (X0 + LEN + 0.13, LANE_Y - WID / 2),
]  # 앞뒤 칸의 이웃 (장면)


def to_map(p):
    c, s = math.cos(ROT), math.sin(ROT)
    return (OFF[0] + c * p[0] - s * p[1], OFF[1] + s * p[0] + c * p[1])


def seg(a, b):
    """Return the (theta, d, s0, s1) map line of scene segment a-b."""
    a, b = to_map(a), to_map(b)
    th = math.atan2(b[1] - a[1], b[0] - a[0]) % math.pi
    e, n = (math.cos(th), math.sin(th)), (-math.sin(th), math.cos(th))
    sa, sb = sorted((a[0] * e[0] + a[1] * e[1], b[0] * e[0] + b[1] * e[1]))
    return th, a[0] * n[0] + a[1] * n[1], sa, sb


LANE = seg((0.2, LANE_Y), (1.1, LANE_Y))


def curb(w=WID):
    return seg((0.2, LANE_Y - w), (1.1, LANE_Y - w))


def div(x, w=WID):
    return seg((x, LANE_Y - w), (x, LANE_Y))


ROBOT = to_map((0.3, 0.0)) + (ROT,)  # 로봇: 차선 위, 칸 쪽 진행


def run(lines, free=True, cars=CARS, diag=None, mem=None):
    fp = mem.fp if mem else FusionParams(size_free=free)
    k = [i / 100 for i in range(-4, 5)]  # 이웃 = 라이다 물체 칸 (1 cm 격자, 모양 무관)
    occ = [to_map((x + a, y + b)) for x, y in cars for a in k for b in k]
    return fuse(lines, ROBOT, fp, diag=diag, occ=occ, mem=mem)


def center_err(f, length=LEN):
    x, y = to_map((X0 + length / 2, LANE_Y - WID / 2))
    return math.hypot(f.cx - x, f.cy - y)


def test_four_sides_measured_size():
    got = run([LANE, curb(), div(X0), div(X0 + LEN)])
    assert got, '칸 못 찾음'
    f = got[0]
    assert center_err(f) < 0.001
    assert abs(f.length - LEN) < 0.001 and abs(f.width - WID) < 0.001
    assert (f.src['near'], f.src['far'], f.src['curb']) == ('cam', 'cam', 'cam')


def test_standard_mode_uses_standard_width():
    wide = FusionParams.width + 2 * FusionParams.tol_w  # 표준 폭 허용 범위 밖의 연석 선
    got = run([LANE, curb(wide), div(X0), div(X0 + LEN)], free=False)
    assert (
        got
        and got[0].src['curb'] == 'std'
        and abs(got[0].width - FusionParams.width) < 1e-9
    )


def test_one_divider_is_not_a_slot():
    assert run([LANE, curb(), div(X0)], cars=[]) == []
    assert run(
        [LANE, curb(), div(X0)], free=False, cars=[]
    )  # 표준 방식은 선 하나 + 표준 길이


def test_no_curb_line():
    diag = {}
    assert run([LANE, div(X0), div(X0 + LEN)], diag=diag) == []
    assert diag['reason'] == 'no curb line'


def test_lidar_gap_only_is_not_a_slot():
    assert run([LANE, curb()]) == []
    assert run([LANE, curb()], free=False) == []  # 표준 방식도 나눔 선 없이는 칸 없음


def test_length_limits():
    assert run([LANE, curb(), div(X0), div(X0 + 0.150)], cars=[]) == []
    assert run([LANE, curb(), div(X0), div(X0 + 0.320)], cars=[]) == []
    got = run([LANE, curb(), div(X0), div(X0 + 0.400)], cars=[])
    assert got and all(abs(f.length - 0.200) < 0.001 for f in got)


def test_inner_line_is_not_curb():
    got = run([LANE, curb(0.100), curb(), div(X0), div(X0 + LEN)])
    assert got and abs(got[0].width - WID) < 0.001


def test_two_slots_gap_is_split():
    got = run([LANE, curb(), div(X0 - LEN), div(X0 + LEN)], cars=CARS[:1])
    assert got, '칸 못 찾음'
    f = got[0]
    assert center_err(f) < 0.001 and abs(f.length - LEN) < 0.001
    assert (f.src['near'], f.src['far']) == ('pitch', 'cam')


def test_memory_keeps_dividers_and_width():
    mem = DividerMemory(FusionParams(size_free=True))
    for _ in range(2):
        mem.update([LANE, curb(), div(X0)], ROBOT)
    got = run([LANE, div(X0 + LEN)], mem=mem)  # 앞 선·연석 선은 지도에서 사라짐
    assert got and center_err(got[0]) < 0.001
    assert abs(got[0].length - LEN) < 0.001 and abs(got[0].width - WID) < 0.001


def test_memory_needs_two_sightings():
    mem = DividerMemory(FusionParams(size_free=True))
    mem.update([LANE, curb(), div(X0)], ROBOT)
    assert run([LANE, curb(), div(X0 + LEN)], cars=[], mem=mem) == []
