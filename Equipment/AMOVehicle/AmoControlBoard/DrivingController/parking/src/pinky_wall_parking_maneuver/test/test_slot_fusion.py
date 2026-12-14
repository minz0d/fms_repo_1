"""src/pinky_wall_parking_maneuver/test/test_slot_fusion.py - slot_fusion 단위 시험

역할: 장면 (230 x 120 칸 3 개, 가운데 빈 칸, 앞뒤 칸에 차) 의 선과 차 중심을 돌리고 옮겨 넣어 빈 칸을 찾는지 확인.
방법: line_map.lines 와 같은 (theta, d, s0, s1) 선을 직접 만든다 (장면 좌표 -> 지도: 20 deg 회전 + (0.3,
      -0.1) 이동).
      - 나눔 선 두 개: 빈 칸 중심 1 mm, 방향 0.1 deg, 앞뒤 출처 cam
      - 먼 쪽 나눔 선만: near = std (표준 길이), far = cam
      - 나눔 선 없음: 후보 없음 (라이다만으로 칸을 만들지 않음, 12-13 원통 규칙 없앰)
      - 빈 칸에 차가 있으면 그 칸은 후보가 아님. 차선 쪽 선이 없는 곳 (첫 나눔 선 앞) 은 칸이 아님
      - 차선 쪽 선이 없으면 후보 없음
      - 로봇 옆을 지나는 긴 수직 선이 있어도 차선 쪽 선을 고름 (진행 방향과 나란한 선만)
      - 칸 위치는 카메라 나눔 선이 정함 (5·20 mm 옮긴 선 그대로, cam+lidar)
      - 차선 쪽 선이 6 mm 떨어진 긴 조각 + 로봇 쪽 짧은 조각으로 나뉘어도 한 선으로 묶어 빈 칸을 찾음
      - diag 이유: ok / no lane line / no raw cands / outside lane / occupied
      - 차선 쪽 선과 연석 선 끝을 잇는 기울어진 가짜 선 (시뮬 로그, 약 -23 deg) 이 있어도 차선 쪽 선을 고름
      - 표준 칸 크기 기본값 = 실물 판 (안쪽 230 x 120 + 선 폭 10) 의 선 가운데 간격: 나눔 선 하나로 채운 칸 중심이 맞음
      - sure (믿을 거리 안에서 본 선) 를 넘기면 나눔 선·연석 선은 그 선만: 멀리서만 봐 20 mm 어긋난 먼 쪽 나눔 선,
        10 mm 가깝게 잰 연석 선은 안 쓰고 가까이서 본 나눔 선 + 표준 길이·표준 폭으로 칸 중심 1 mm 안.
        sure 에 연석 선이 있어도 폭은 표준 (잰 값은 src 기록). sure 에 나눔 선이 없으면 카메라 앞뒤 경계인 후보 없음
      - pick_along: 세 칸이 모두 비면 차선 방향 순서로 1·2·3 번째 = 앞·가운데·뒤 칸, 4 번째는 없음.
        앞 칸에 물체가 있으면 1 번째 = 가운데 칸
실행: cd ~/pinky_wall_parking && python3 -m pytest -q
        src/pinky_wall_parking_maneuver/test/test_slot_fusion.py
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import math  # 각도

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.fusion_params import pick_along  # n 번째 빈 칸
from pinky_wall_parking_maneuver.slot_fusion import fuse  # 시험 대상
from slot_fusion_helpers import (
    CARS,
    CURB,
    EMPTY,
    FP,
    LANE,
    OFF,
    ROT,
    cells,
    div,
    err,
    run,
    seg,
    to_map,
)


def test_two_dividers():
    f = run([LANE, CURB, div(0.485), div(0.715)])[0]
    d, a = err(f)
    assert d < 0.001 and a < 0.1 and f.side == 1
    assert abs(f.length - 0.23) < 1e-6 and abs(f.width - 0.12) < 1e-6
    src = (f.src['near'], f.src['far'], f.src['curb'])
    assert src == ('cam', 'cam', 'std (cam 0.1200)')  # 폭은 표준, 잰 값은 기록


def test_dividers_and_curb_come_from_sure_lines_only():
    # 멀리서만 봐 10 mm 가깝게 잰 연석 선
    far_curb = seg((0.255, -0.25), (0.945, -0.25))
    lines = [LANE, far_curb, div(0.485), div(0.735)]
    occ = cells(CARS)
    robot = to_map((0.3, 0.0)) + (ROT,)
    assert err(run(lines)[0])[0] > 0.005  # 멀리서 본 먼 쪽 나눔 선 (20 mm 어긋남) 을 씀
    f = fuse(lines, robot, FP, occ=occ, sure=[LANE, div(0.485)])[
        0
    ]  # 가까이서 본 것은 앞쪽 나눔 선뿐 -> 표준 길이, 표준 폭
    src = (f.src['near'], f.src['far'], f.src['curb'])
    assert err(f)[0] < 0.001 and src == ('cam', 'std', 'std')
    assert abs(f.width - FP.width) < 1e-6
    g = fuse(lines, robot, FP, occ=occ, sure=[LANE, CURB, div(0.485)])[0]
    # 가까이서 본 연석 선도 폭에는 안 씀 (기록만)
    assert g.src['curb'] == 'std (cam 0.1200)' and err(g)[0] < 0.001
    none = fuse(lines, robot, FP, occ=occ, sure=[LANE])  # 가까이서 본 나눔 선 없음
    assert none == []


def test_far_divider_only_uses_standard_length():
    f = run([LANE, CURB, div(0.715)])[0]
    assert err(f)[0] < 0.001 and (f.src['near'], f.src['far']) == ('std', 'cam')


def test_default_standard_is_the_real_board_line_centre_spacing():
    ln, wd = 0.230 + 0.010, 0.120 + 0.010  # 실물 판: 칸 안쪽 + 선 폭 = 선 가운데 간격
    # 차선, 먼 나눔 선
    lane = seg((0.0, -0.14), (3 * ln, -0.14))
    far = seg((2 * ln, -0.14 - wd), (2 * ln, -0.14))
    f = fuse([lane, far], to_map((0.1, 0.0)) + (ROT,))[
        0
    ]  # 연석 선·앞 나눔 선은 못 봄 = 표준으로 채움
    x, y = to_map((1.5 * ln, -0.14 - wd / 2))
    assert math.hypot(f.cx - x, f.cy - y) < 1e-6 and (f.src['near'], f.src['curb']) == (
        'std',
        'std',
    )


def test_no_divider_is_no_slot_even_between_objects():
    assert run([LANE]) == []  # 앞뒤 칸에 물체가 있어도 나눔 선 없이는 칸 없음


def test_occupied_and_unlined_slots_rejected():
    full = run(
        [LANE, CURB] + [div(x) for x in (0.255, 0.485, 0.715, 0.945)], CARS + [EMPTY]
    )
    assert all(err(f)[0] > 0.1 for f in full)  # 차가 있는 빈 칸은 아님
    front = run([LANE, CURB, div(0.255)], [])  # 첫 나눔 선 앞은 선 없음
    assert front and all(
        math.cos(ROT) * (f.cx - OFF[0]) + math.sin(ROT) * (f.cy - OFF[1]) > 0.25
        for f in front
    )
    assert run([div(0.485), div(0.715)]) == []  # 차선 쪽 선 없음


def test_lane_follows_heading():
    long_div = seg((0.715, -0.30), (0.715, 0.0))  # 로봇 옆을 지나는 긴 수직 선
    f = run([LANE, CURB, long_div], x=0.715)[0]
    assert err(f)[0] < 0.001


def test_camera_sets_the_slot_position():
    for shift in (
        0.005,
        0.020,
    ):  # 나눔 선을 옮겨도 그 선이 칸 위치 (라이다는 빈 칸 확인만)
        f = run([LANE, CURB, div(0.715 + shift)])[0]
        assert f.src['check'] == 'cam+lidar' and abs(err(f)[0] - shift) < 1e-6


def test_split_lane_pieces_are_grouped():
    long_lane = seg((0.255, -0.143), (0.945, -0.143))  # 지도에서 나뉜 차선 쪽 선
    short_piece = seg((0.590, -0.137), (0.748, -0.137))  # 로봇 쪽 6 mm, 짧음 (0.158 m)
    f = run([long_lane, short_piece, CURB, div(0.715)])[0]
    assert err(f)[0] < 0.003 and f.src['check'] == 'cam+lidar'


def test_diag_reasons():
    d = {}
    assert run([LANE, CURB, div(0.485), div(0.715)], diag=d) and d['reason'] == 'ok'
    assert run([div(0.485), div(0.715)], diag=d) == [] and d == {
        'reason': 'no lane line',
        'along': 0,
        'longest': 0.0,
    }
    assert run([LANE], [], diag=d) == [] and (d['reason'], d['divs']) == (
        'no raw cands',
        0,
    )
    assert abs(d['lane_len'] - 0.69) < 1e-3 and abs(d['lane_deg']) < 0.1
    ends = [to_map((0.255, -0.14)), to_map((0.945, -0.14))]  # 차선 쪽 선 끝점 (지도)
    assert all(
        abs(p[i] - q[i] * 1000) <= 1
        for p, q in zip(d['lane_p'], ends, strict=False)
        for i in (0, 1)
    )
    short_lane = seg((0.255, -0.14), (0.450, -0.14))  # 보인 구간이 칸 앞에서 끝남
    assert run([short_lane, div(0.715)], [], diag=d) == []
    assert (d['reason'], d['raw'], d['in_lane']) == ('outside lane', 2, 0)
    assert (
        run([LANE, CURB, div(0.485), div(0.715)], CARS + [EMPTY], diag=d) == []
    )  # 칸마다 차
    assert d['reason'] == 'occupied' and d['in_lane'] > 0


def test_slanted_fake_line_is_not_lane():
    fake = seg((0.446, -0.157), (0.700, -0.265))  # 늘리면 로봇 쪽으로 가까워짐
    for x in (0.2, 0.3, 0.4):
        d = {}
        f = run([fake, LANE, CURB, div(0.485), div(0.715)], x=x, diag=d)
        assert f and err(f[0])[0] < 0.001 and abs(d.get('lane_deg', 0.0)) < 0.1


def test_pick_along_counts_free_slots_in_lane_order():
    lines = [LANE, CURB] + [div(x) for x in (0.255, 0.485, 0.715, 0.945)]
    robot = to_map((0.3, 0.0)) + (ROT,)

    def along(occ, n):
        f = pick_along(fuse(lines, robot, occ=occ), n, 'cam+lidar')  # 칸 중심 (장면 x)
        return f and math.cos(ROT) * (f.cx - OFF[0]) + math.sin(ROT) * (f.cy - OFF[1])

    free = [to_map((2.0, 2.0))]  # 칸 밖의 라이다 점 (세 칸 모두 빔)
    assert [round(along(free, n), 3) for n in (1, 2, 3)] == [
        0.370,
        0.600,
        0.830,
    ] and along(free, 4) is None
    assert round(along([to_map((0.370, -0.200))], 1), 3) == 0.600  # 앞 칸에 물체
