"""src/pinky_wall_parking_maneuver/test/test_lot_free_slow.py - 화살표를 보면 느리게 단위 시험

역할: 화살표 한 바퀴 (lot_free) 가 보이는 거리 안에 k 장이 나오도록 속도를 줄이는지 확인한다.
      - 보이는 거리 (arrow_view.view_left): 실물 카메라 파일로 12-16 실물 회차의 둘째 꺾음 화살표 (3.2 cm 창)
        와 출구 화살표 (8.8 cm 창) 의 남은 거리가 맞는지
      - 속도 한도 = 남은 거리 / ((남은 장 수 + 1) x 가장 긴 간격), 간격을 못 잰 첫 화살표는 그대로
      - (v, w) 같은 비율로 줄이고, 보이는 끝을 지나면 풂
      - 튄 장 하나: 12-16 실물 2 회차 첫 U 턴 8 장 (3 번째 머리가 7~10 mm 튐) -> 옛 규칙 (마지막 k 장) 은
        못 하고, 맞는 묶음은 7 번째 장에서 확정
      - 한 바퀴: 둘째·출구 화살표가 3.2 cm 창 (영상 0.25 s 간격) 이면 느리게 해야 넷 다 확정, 안 느리면 대비책
실행: cd ~/pinky_wall_parking && python3 -m pytest -q
        src/pinky_wall_parking_maneuver/test/test_lot_free_slow.py
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import math  # 각도
from pathlib import Path  # 카메라 파일

# --- 외부 라이브러리 ---------------------------------------------------------------
import pytest  # 시험
from lot_drive_helpers import ODOM0  # odom 출발

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.arrow_view import view_left  # 더 보이는 거리
from pinky_wall_parking_maneuver.free_geom import agreeing, arrow_hit  # 묶음, 한 장
from pinky_wall_parking_maneuver.lot_arrow import settled  # 옛 확정 규칙
from pinky_wall_parking_maneuver.lot_drive import LotDrive  # 시험 대상
from pinky_wall_parking_maneuver.pose_math import compose, relative  # 자세
from test_lot_free import ARROWS, LOT, events, lap  # 한 바퀴 흉내

K, TOL = 6, 0.005  # 확정 장 수·허용 (탐색과 같음)
CAM = (
    Path(__file__).resolve().parents[2]
    / 'pinky_wall_parking_vision/config/camera_pinky1.yaml'
)
FRAME = 0.25  # 가짜 화살표 노드 영상 처리 간격 (s, 12-16 실물 0.25~0.27)
WIDE = (0.16, 0.355)  # 가짜 카메라가 보는 앞 거리 (두 끝 모두 이 안)
CROSS, ALONG = (
    (0.323, 0.355),
    (0.203, 0.355),
)  # 3.2 cm 창: 가로 놓인 / 세로 (0.12 m) 화살표
SIDE = 0.2  # 가짜 카메라 옆 반폭


def test_the_view_left_matches_the_real_run_windows():
    pytest.importorskip('cv2')
    from pinky_wall_parking_vision.arrow_find import ArrowEye  # 카메라 (cv2)

    eye = ArrowEye(str(CAM), TOL)
    cases = (  # 본 로봇 자세, 꼬리, 머리 (12-16 실물 기록), 보이는 끝 (cm 계산)
        ((0.24, 0.716, -math.pi / 2), (0.2783, 0.3732), (0.4083, 0.3728), 0.695),
        ((1.4087, 0.37, 0.0), (1.627, 0.3945), (1.7542, 0.397), 1.488),
    )
    for robot, tail, head, end in cases:
        rel = [relative(robot, (*p, 0.0))[:2] for p in (tail, head)]
        left = view_left(eye.cam, eye.lp, eye.far, (0.0, 0.0, 0.0), rel, TOL)
        gone = abs(end - (robot[1] if robot[2] else robot[0]))
        assert abs(left - gone) < 2 * TOL


RUN2 = (  # 12-16 arrowchk_free_x2_2 첫 U 턴 (꼬리, 머리) 8 장, 3 번째가 튐
    ((0.2562, 1.1513), (0.2483, 1.0285)),
    ((0.2589, 1.1527), (0.2527, 1.0296)),
    ((0.2668, 1.1525), (0.259, 1.031)),
    ((0.2596, 1.1526), (0.2517, 1.0285)),
    ((0.2574, 1.1531), (0.2493, 1.0284)),
    ((0.2593, 1.1553), (0.2502, 1.0277)),
    ((0.2551, 1.1514), (0.2482, 1.0269)),
    ((0.2562, 1.1553), (0.249, 1.0248)),
)


def test_one_jumping_sighting_no_longer_blocks_the_confirm():
    hits = [arrow_hit(*s) for s in RUN2]
    assert all(settled(hits[:n], K, TOL) is None for n in range(K, 9))  # 옛 규칙
    sizes = [len(agreeing(hits[:n], TOL)) for n in range(1, 9)]
    assert sizes.index(K) == 6  # 7 번째 장에서 6 장 묶음
    assert not any((g[:2] == hits[2][:2]).all() for g in agreeing(hits[:7], TOL))


def drive():
    d = LotDrive(LOT, 'parallel', 0.49)
    d.use_free(K, TOL)
    assert d.begin(ODOM0, 0.0)
    return d


def test_the_limit_leaves_room_for_the_frames_still_needed():
    d = drive()
    d.see_arrow((1.0, 1.0), (0.9, 1.0), ODOM0, 0.0, 0.05)  # 간격 아직 없음
    assert d.fslow is None
    d.see_arrow((1.0, 1.0), (0.9, 1.0), ODOM0, 0.3, 0.04)
    lim, _, _ = d.fslow
    assert lim == pytest.approx(0.04 / ((K - 2 + 1) * 0.3))
    assert events(d, 'free_slow')[-1]['need'] == K - 2


def test_the_command_scales_down_and_frees_past_the_view_end():
    d = drive()
    d.fslow = (0.01, (2.0, 1.135), (-1.0, 0.0))  # 앞 (-x) 0.1 m 에서 보이는 끝
    assert d.slow_cmd((2.1, 1.135, math.pi), 0.06, 0.12) == pytest.approx((0.01, 0.02))
    assert d.slow_cmd((1.99, 1.135, math.pi), 0.06, 0.12) == (0.06, 0.12)
    assert d.fslow is None


def camera(views):
    """Fake arrow node: every FRAME s, the arrows in views (name -> near, far) in
    view, with t and the view left (the nearest end down to near).
    """

    def cam(d, true, odom, t):
        if math.remainder(t, FRAME) ** 2 > 1e-8:
            return
        for name, (near, far) in views.items():
            rel = [relative(true, (*p, 0.0)) for p in ARROWS[name]]
            if all(near < r[0] < far and abs(r[1]) < SIDE for r in rel):
                ends = [compose(odom, r)[:2] for r in rel]
                left = min(r[0] for r in rel) - near
                d.see_arrow(*ends, odom, t, left)

    return cam


SLIM_LAP = {'entry': WIDE, 'uturn_0': WIDE, 'uturn_1': CROSS, 'exit': ALONG}


def test_slowing_in_a_short_view_confirms_all_four_arrows():
    d, _ = lap(None, camera(SLIM_LAP))
    assert [r['arrow'] for r in events(d, 'free_arrow')] == list(SLIM_LAP)
    assert not events(d, 'free_map') and events(d, 'free_slow')
    assert d.state == 'EXITED' and d.records[-1]['reason'] == 'free: exit arrow head'


def test_without_slowing_the_short_view_falls_back_to_the_map(monkeypatch):
    monkeypatch.setattr(LotDrive, 'slow_cmd', lambda self, odom, v, w: (v, w))
    d, _ = lap(None, camera(SLIM_LAP))
    assert events(d, 'free_map')
