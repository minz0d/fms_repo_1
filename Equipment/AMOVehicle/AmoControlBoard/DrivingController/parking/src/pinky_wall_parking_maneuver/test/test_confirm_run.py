"""src/pinky_wall_parking_maneuver/test/test_confirm_run.py - 칸 확정·줄 끝 미루기 시험

역할: confirm_run (평행·직각 탐색 공용) 의 두 규칙과, 두 탐색이 그것을 같은 뜻으로 쓰는지 확인한다.
      - 줄의 마지막 칸: 확정 장 수를 채우기 전에 줄 끝이 와도 확정까지 감 (12-13 실물 칸 C 의 후보 값)
      - 빈 칸 없는 줄 (후보 없음): 줄 끝을 한 장도 미루지 않음
      - 확정 안 되는 (흔들리는) 후보: confirm_k 장까지만 미루고 줄 끝
      - 후보가 끊김: 그 영상에 바로 줄 끝
      직각 탐색 계산 (PerpSearchCore) 은 칸 찾기만 가짜로 바꿔 image -> settle / stop 흐름을 그대로 돌린다.
실행: python3 -m pytest src/pinky_wall_parking_maneuver/test/test_confirm_run.py
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
from types import SimpleNamespace as NS  # 가짜 후보

# --- 외부 라이브러리 ---------------------------------------------------------------
import numpy as np  # 빈 영상
import pytest  # 경우별 시험
from pinky_wall_parking_maneuver.confirm_run import Hold, confirm  # 시험 대상
from pinky_wall_parking_maneuver.fusion_params import FusionParams  # 합치기 설정
from pinky_wall_parking_maneuver.obstacles import ObsParams  # 내 로봇 치수
from pinky_wall_parking_maneuver.search_params import DEFAULTS  # 탐색 파라미터

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver import perp_search_core as psc  # 직각 탐색 계산

K, TOL = DEFAULTS['confirm_k'], DEFAULTS['confirm_tol']
REAL_C = [0.778, 0.782, 0.785, 0.785, 0.785, 0.785, 0.786]  # 12-13 칸 C 후보 x (m)
SHAKY = [0.70 + 0.02 * (i % 2) for i in range(3 * K)]  # 20 mm 씩 흔들림 = 확정 안 됨
END = 'row end'


def drive(xs, end_from):
    """Feed one candidate x (None = no candidate) per image through confirm and Hold,
    the row end signal on from image end_from. Return ('DONE' | 'END' | None, image).
    """
    hits, hold = [], Hold(K)
    for i, x in enumerate(xs):
        done = False
        if x is not None:
            hits, _, done = confirm(hits, NS(cx=x, cy=-0.133), K, TOL)
        if done:
            return 'DONE', i
        if hold.update(END if i >= end_from else None, x is not None):
            return 'END', i
    return None, len(xs)


def test_confirm_needs_k_candidates_within_tol_of_their_mean():
    hits, done = [], False
    for i in range(K):
        assert not done
        hits, spread, done = confirm(hits, NS(cx=0.5 + 0.001 * (i % 2), cy=0.0), K, TOL)
    assert done and len(hits) == K and spread == pytest.approx(0.0005)
    hits, spread, done = confirm(hits, NS(cx=0.5 + 2 * TOL, cy=0.0), K, TOL)
    assert not done and len(hits) == K  # 튄 후보 하나: 창은 k 개 그대로, 확정 아님


def test_the_last_slot_is_confirmed_though_the_row_ends_first():
    assert drive(REAL_C[:K], end_from=K - 1) == (None, K)  # 6 장째: 퍼짐 > 5 mm, 미룸
    assert drive(REAL_C, end_from=K - 1) == ('DONE', K)  # 다음 장에 칸 C 확정
    assert drive(REAL_C, end_from=0) == ('DONE', K)  # 줄 끝이 훨씬 먼저 와도 같음


def test_a_row_without_candidates_ends_at_once():
    assert drive([None] * 10, end_from=4) == ('END', 4)
    assert drive([None] * 10, end_from=0) == ('END', 0)


def test_a_candidate_that_never_confirms_is_held_k_images_only():
    assert drive(SHAKY, end_from=2) == ('END', 2 + K)  # k 장 미루고 그다음 장에 줄 끝
    assert drive(SHAKY, end_from=10**6) == (None, len(SHAKY))  # 줄 끝 없으면 계속


def test_the_row_ends_on_the_first_image_without_a_candidate():
    assert drive([0.7, 0.72, 0.7, None, 0.7], end_from=1) == ('END', 3)


def test_hold_passes_no_end_and_counts_only_held_images():
    hold = Hold(2)
    assert hold.update(None, True) is None and hold.held == 0
    assert hold.update(END, True) is None and hold.update(END, True) is None
    assert hold.update(END, True) == END  # k 장 넘으면 넘김
    assert Hold(0).update(END, True) == END  # k 0 = 미루지 않음


def perp_core(monkeypatch, xs):
    """Return a PerpSearchCore whose slot finder gives one free candidate at each x
    of xs in turn (None = none); image, confirm, settle and stop are the real code.
    """
    p = {**DEFAULTS, 'camera_file': '', 'slot_side': 1}
    core = psc.PerpSearchCore(p, FusionParams(), ObsParams(), (0.18, 0.15))
    feed = iter(xs)

    def find(*args):
        x = next(feed)
        if x is None:
            return []
        c = NS(cx=x, cy=0.3, free=True, x0=x - 0.075, x1=x + 0.075, q0=0.2, yaw=0)
        c.one = False  # 쌍으로 찾은 후보
        return [c]

    monkeypatch.setattr(psc, 'find_perp', find)
    monkeypatch.setattr(psc, 'entrance', lambda *a: None)
    monkeypatch.setattr(psc, 'dividers', lambda *a: [])
    monkeypatch.setattr(core.map, 'add', lambda *a: None)
    monkeypatch.setattr(core.map, 'lines', lambda: [])
    return core


def perp_drive(core, n, stop_at):
    """Give n images, the map road end told before image stop_at (robot standing).
    Return ('DONE' | 'END', image) or (None, n).
    """
    img = np.zeros((4, 4, 3), np.uint8)
    for i in range(n):
        if i == stop_at and core.stop(END):
            return 'END', i
        if core.image(img, (0.0, 0.0, 0.0), 0.2 * i):
            assert core.end is None  # 확정이면 줄 끝 기록 없음
            return 'DONE', i
        if core.end:
            return 'END', i
    return None, n


def test_perp_last_slot_is_confirmed_after_the_road_end(monkeypatch):
    core = perp_core(monkeypatch, REAL_C)
    assert perp_drive(core, len(REAL_C), stop_at=3) == ('DONE', K)
    assert core.goal()[0][0] == pytest.approx(np.mean(REAL_C[1:]))


def test_perp_full_row_ends_when_told(monkeypatch):
    core = perp_core(monkeypatch, [None] * 8)
    assert perp_drive(core, 8, stop_at=5) == ('END', 5)  # 알린 그 자리에서 바로


def test_perp_shaky_candidate_is_held_k_images_only(monkeypatch):
    core = perp_core(monkeypatch, SHAKY)
    assert perp_drive(core, len(SHAKY), stop_at=2) == ('END', 2 + K)


def test_perp_row_ends_when_the_candidate_stops(monkeypatch):
    core = perp_core(monkeypatch, [0.7, 0.72, 0.7, None, 0.7])
    assert perp_drive(core, 5, stop_at=1) == ('END', 3)
