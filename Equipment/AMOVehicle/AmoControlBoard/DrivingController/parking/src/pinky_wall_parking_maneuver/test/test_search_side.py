"""src/pinky_wall_parking_maneuver/test/test_search_side.py

탐색이 반대편 (차로 쪽) 칸 후보를 확정에 쓰지 않는지 시험

역할: SearchCore.check 에 칸 후보를 넣어, slot_side 와 다른 쪽 후보는 최근 후보 (hits) 에 들어가지 않고 확정되지
      않는지, 같은 쪽 후보만 confirm_k 개 모이면 확정되는지 확인한다 (12-04 시뮬 50 mm/s BC_A_r: 선을 잃은 뒤 반대편 칸을
      확정해 주차 실패). check 만 부름 (가짜 self).
실행: cd ~/pinky_wall_parking && python3 -m pytest -q
        src/pinky_wall_parking_maneuver/test/test_search_side.py
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
from types import SimpleNamespace  # 가짜 탐색 상태

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.fusion_params import FusedSlot  # 칸 후보
from pinky_wall_parking_maneuver.search_core import SearchCore  # 시험 대상

SRC = {'lane': 'cam', 'curb': 'cam', 'near': 'cam', 'far': 'cam', 'check': 'cam+lidar'}


def fake(side=1, k=6):
    """Return a stand-in for the search state with the attributes check() uses."""
    return SimpleNamespace(
        p={
            'pick': 0,
            'need': 'cam+lidar',
            'confirm_k': k,
            'confirm_tol': 0.005,
            'slot_side': side,
        },
        hits=[],
        skip=[],
        dbg_t=-1e9,
        log=[],
        last={},
        cands=[],
        track=SimpleNamespace(occupied=lambda: []),  # 라이다 물체 칸 (로그 글에만 씀)
    )


def slot(y, side):
    return FusedSlot(0.6, y, 0.0, 0.23, 0.12, side, dict(SRC))


def test_wrong_side_never_confirms():
    core = fake()
    done = [
        SearchCore.check(core, [slot(-0.081, -1)], 6, {'reason': 'ok'}, 0.0)
        for _ in range(8)
    ]
    assert core.hits == [] and not any(done) and 'wrong_side 1' in core.log[0]


def test_right_side_kept_when_both_seen():
    core = fake()
    done = [
        SearchCore.check(
            core, [slot(-0.081, -1), slot(-0.200, 1)], 6, {'reason': 'ok'}, 0.0
        )
        for _ in range(6)
    ]
    assert all(h.side == 1 for h in core.hits) and done == [False] * 5 + [True]
