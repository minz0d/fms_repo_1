"""src/pinky_wall_parking_maneuver/test/test_slot_skip.py - 계획 실패한 칸 건너뛰기 시험

역할: 주차 경로를 못 만든 칸을 다시 탐색에서 건너뛰는 부분 (slot_skip) 을 확인한다.
      - 실패 이유 (plan_why): 실제 직각 계획기로 출발 자리 막힘 / 칸 막힘, 탐색 뒤 실패는 노드 한도 / 길 없음
      - 주차 노드 상태 글: 'FAIL no path (이유)' (lot_drive 가 다른 칸으로 감), 시험 스위치는 첫 계획만 실패
      - 건너뛸 칸: 칸 중심이 후보 사각형 안이면 그 후보 제외, 옆 칸 (칸 폭·길이만큼 떨어짐) 은 남김
        (직각 탐색 계산, 평행 확정 계산 둘 다)
      - 탐색 노드 다시 시작: 넘긴 칸을 기억 (take_skip), 평행 max_dist 기준·직각 탐색 기준은 첫 출발 그대로
실행: cd ~/pinky_wall_parking && python3 -m pytest -q
        src/pinky_wall_parking_maneuver/test/test_slot_skip.py
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import math  # 각도
from types import SimpleNamespace as NS  # 가짜 노드

# --- 외부 라이브러리 ---------------------------------------------------------------
import pytest  # 기어별 시험
from pinky_wall_parking_maneuver.car_path import CarParams  # 차량
from pinky_wall_parking_maneuver.fusion_params import FusedSlot  # 평행 칸 후보
from pinky_wall_parking_maneuver.obstacles import ObsParams  # 차체
from pinky_wall_parking_maneuver.parallel_state import ParallelState  # 상태 글
from pinky_wall_parking_maneuver.perp_find import PerpCand  # 직각 칸 후보
from pinky_wall_parking_maneuver.perp_park import plan_perp  # 직각 계획
from pinky_wall_parking_maneuver.perp_search_core import PerpSearchCore
from pinky_wall_parking_maneuver.pose_math import compose  # 자세 곱
from pinky_wall_parking_maneuver.search_core import SearchCore  # 평행 확정
from pinky_wall_parking_maneuver.search_inputs import SearchInputs  # take_skip
from pinky_wall_parking_maneuver.slot_parallel import Slot, SlotParams  # 칸
from pinky_wall_parking_maneuver.slot_skip import NO_PATH, covers, plan_why

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver import perp_search_core, perp_search_node

SLOT, START = Slot(0.79, 0.88, -math.pi / 2), (1.01, 1.05, math.pi)  # 12-15 N2 모양
SRC = {'lane': 'cam', 'curb': 'cam', 'near': 'cam', 'far': 'cam', 'check': 'cam+lidar'}


@pytest.mark.parametrize('gear', [1, -1])
@pytest.mark.parametrize(
    'cells, reason',
    [
        ([], 'ok'),
        ([START[:2]], 'start blocked'),
        ([(SLOT.cx, SLOT.cy)], 'slot blocked'),
    ],
)  # 물체 점: 없음 / 멈춘 자리 / 칸 가운데
def test_reason_from_the_real_planner(gear, cells, reason):
    sp, why = SlotParams(length=0.18, width=0.15, entry_gear=gear), {}
    gears = plan_perp(START, SLOT, cells, CarParams(), ObsParams(), sp, why=why)
    assert why['reason'] == reason and (gears is not None) == (reason == 'ok')


@pytest.mark.parametrize('expanded, reason', [(8000, 'search limit'), (10, 'no way')])
def test_reason_after_the_search_started(expanded, reason):
    planner = NS(free=lambda pose: True, grid=object(), expanded=expanded)
    planner.hp = NS(max_nodes=8000)
    assert plan_why(planner, START) == reason


def park_node(switch=False):
    """Return a fake parking node with the ParallelState plan methods."""
    node = NS(phase='PLAN', t0=1.0, gears=None, seen=[], now=lambda: 2.0)
    node.get_parameter = lambda name: NS(value=switch)
    node.set_phase = lambda ph: (setattr(node, 'phase', ph), node.seen.append(ph))
    for name in ('plan_done', 'test_drop'):
        setattr(node, name, getattr(ParallelState, name).__get__(node))
    return node


def test_plan_failure_text_names_the_reason():
    node = park_node()
    node.plan_done(1.0, 'slot blocked')
    assert node.seen == [f'{NO_PATH} (slot blocked)']
    assert node.phase.startswith('FAIL')  # 다른 도구: FAIL 로 시작하는 글 그대로


def test_switch_fails_only_the_first_found_plan():
    off, why = park_node(False), {}
    assert off.test_drop(['g'], why) == ['g'] and why == {}
    on = park_node(True)
    assert on.test_drop(None, why) is None and why == {}  # 진짜 실패는 그대로
    assert on.test_drop(['g'], why) is None and why['reason'] == 'test switch'
    assert on.test_drop(['g'], {}) == ['g']  # 다음 칸은 진짜 계획


def perp(cx, cy=-0.265, free=True):
    return PerpCand(cx, cy, -math.pi / 2, cx - 0.075, cx + 0.075, 0.175, free)


def test_skipped_center_covers_only_its_own_slot():
    skip = [(0.575, -0.265, -math.pi / 2)]
    assert covers(perp(0.58), skip, 0.18, 0.15)  # 다시 잰 같은 칸 (5 mm 차이)
    assert not covers(perp(0.725), skip, 0.18, 0.15)  # 옆 칸 (칸 폭 150 mm 옆)
    par = FusedSlot(0.6, -0.2, 0.0, 0.23, 0.12, 1, dict(SRC))
    assert covers(par, [(0.61, -0.2)], par.length, par.width)
    assert not covers(par, [(0.6 + 0.24, -0.2)], par.length, par.width)  # 앞 칸


def test_perp_search_picks_the_next_free_slot(monkeypatch):
    cands = [perp(0.575), perp(0.725, free=False), perp(0.875)]
    monkeypatch.setattr(perp_search_core, 'find_perp', lambda *a: cands)
    monkeypatch.setattr(perp_search_core, 'entrance', lambda *a: None)
    monkeypatch.setattr(perp_search_core, 'dividers', lambda *a: [])
    core = NS(size=(0.18, 0.15), hits=[], p={'slot_side': 1, 'confirm_k': 6})
    core.p['confirm_tol'], core.fp, core.rays = 0.005, None, NS(seen=len)
    core.map = NS(add=lambda *a: None, lines=list, clear_ahead=None)
    core.track = NS(occluders=lambda r: [], occupied=list, min_hits=3)
    core.settle = lambda done, pending: done
    for skip, best in [([], 0.575), ([(0.575, -0.265)], 0.875)]:
        core.skip, core.hits = skip, []
        PerpSearchCore.image(core, None, (0.3, 0.0, 0.0), 0.0)
        assert core.last['best'][0] == best


def test_parallel_confirm_leaves_out_the_skipped_slot():
    core = SearchCore.__new__(SearchCore)
    core.p = {'pick': 0, 'need': 'cam+lidar', 'confirm_k': 2, 'confirm_tol': 0.005}
    core.p['slot_side'] = 1
    core.hits, core.dbg_t, core.log, core.last = [], -1e9, [], {}
    core.track, core.skip = NS(occupied=list), [(0.6, -0.2)]
    a, b = (FusedSlot(x, -0.2, 0.0, 0.23, 0.12, 1, dict(SRC)) for x in (0.6, 0.84))
    assert core.check([a, b], 6, {'reason': 'ok'}, 0.0) is False
    assert core.check([a, b], 6, {'reason': 'ok'}, 0.0) and core.hits[-1] is b


def test_restart_takes_the_handed_slot_once():
    node = NS(sender=NS(last=None), skips=[], start=(1.0, 2.0, math.pi / 2))
    node.core = NS(skip=None)
    assert SearchInputs.take_skip(node) is False and node.core.skip == []
    node.sender.last = compose(node.start, (0.3, -0.2, 0.0))  # 넘긴 칸 (odom)
    assert SearchInputs.take_skip(node) is True and node.sender.last is None
    assert node.core.skip[0][:2] == pytest.approx((0.3, -0.2))  # 탐색 기준


@pytest.mark.parametrize('handed', [False, True])
def test_perp_restart_keeps_the_search_frame(monkeypatch, handed):
    logs = NS(info=lambda text: None)
    core = NS(skip=[], map=NS(lp=NS(far=0.4)))
    monkeypatch.setattr(perp_search_node, 'PerpSearchCore', lambda *a: core)
    node = NS(odom=(2.0, 0.5, 3.0), phase='DONE', frame=None, start=(1.0, 0.0, 3.1))
    node.p, node.fp, node.op = {'slot_depth': 0.18, 'slot_width': 0.15}, None, None
    node.sender, node.skips = NS(last=(1.5, 0.3, 0.0) if handed else None), []
    node.get_logger, node.set_phase = (lambda: logs), (lambda ph: None)
    node.take_skip = lambda: SearchInputs.take_skip(node)
    perp_search_node.PerpSearchNode.on_start(node, None, NS())
    assert node.start == ((1.0, 0.0, 3.1) if handed else (2.0, 0.5, 3.0))
    assert len(core.skip) == int(handed)
