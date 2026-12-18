"""src/pinky_wall_parking_maneuver/test/test_perp_refit.py

직각 주차 주행 중 다시 잰 칸으로 남은 경로 고치기 시험 (perp_steps 의 take_fix, refit, replan)

역할: 1. 다시 잰 칸은 그 주차 (같은 goal 시각) 를 달리는 중 (DRIVE) 에만 받음
      2. 기어가 바뀐 자리에서 다시 잰 칸이 기어 끝 판정 값 (goal_tol) 넘게 다르면 PLAN -> 그 칸으로 다시 계획 ->
         READY (칸과 경로가 바뀜), 안이면 그대로 달림
      3. 계획이 안 되면 칸과 남은 옛 기어 그대로 READY (주차를 실패로 만들지 않음)
      4. 주차 한 번에 첫 경로의 기어 바뀜 수 (refit_max) 까지만, 계획 중 멈췄으면 결과를 버림 (plan_done)
실행: cd ~/pinky_wall_parking/src/pinky_wall_parking_maneuver && python3 -m pytest -q
        test/test_perp_refit.py
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
from types import SimpleNamespace as NS  # 가짜 노드

# --- 외부 라이브러리 ---------------------------------------------------------------
import pytest  # 근사 비교
from pinky_wall_parking_maneuver.car_path import CarParams  # 기어 끝 판정 값
from pinky_wall_parking_maneuver.parallel_state import ParallelState  # 계획 결과 반영
from pinky_wall_parking_maneuver.slot_parallel import Slot, SlotParams  # 칸

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver import perp_steps  # 시험 대상

OLD = ['g0', 'g1', 'g2']  # 처음 계획한 기어 셋
SLOT = Slot(0.78, 0.87, -1.57, 1)  # 멀리서 확정한 칸
TOL = CarParams().goal_tol


class Now:
    """Run the plan thread body at once (the test stays in one thread)."""

    def __init__(self, target, args, daemon):
        self.run = lambda: target(*args)

    def start(self):
        self.run()


def node(monkeypatch, plan, k=1, during=lambda n: None):
    """Return a fake parking node driving gear k of OLD toward SLOT (goal time 5.0);
    plan = what the planner returns, during(node) runs inside the planner.
    """
    n = NS(phase='DRIVE', goal_t=5.0, t0=1.0, slot=SLOT, fix=None, refits=0, seen=[])
    n.gears, n.follow, n.cells, n.odom = list(OLD), NS(k=k), [], (0.8, 1.0, -2.0)
    n.cp, n.op, n.sp, n.plan_t = CarParams(), None, SlotParams(), 0.0
    n.p, n.refit_max = {'settle': 0.0}, len(OLD) - 1  # 기어 셋 = 바뀜 둘
    logs = NS(info=lambda t: n.seen.append(t), warn=lambda t: n.seen.append('dropped'))
    n.now, n.get_logger, n.get_name = (lambda: 9.0), (lambda: logs), (lambda: 'perp')
    n.set_phase = lambda ph: (setattr(n, 'phase', ph), n.seen.append(ph))
    for name in ('take_fix', 'refit', 'replan', 'gear'):
        setattr(n, name, getattr(perp_steps.PerpSteps, name).__get__(n))
    n.plan_done = ParallelState.plan_done.__get__(n)
    n.asked = []  # 계획에 넣은 (출발 자세, 칸)

    def planner(start, slot, *a):
        n.asked.append((start, slot))
        during(n)
        return plan

    monkeypatch.setattr(perp_steps, 'plan_perp', planner)
    monkeypatch.setattr(perp_steps.threading, 'Thread', Now)
    return n


def moved(dx):
    return (SLOT.cx + dx, SLOT.cy, SLOT.yaw)


def test_fix_is_taken_only_while_driving_to_that_goal(monkeypatch):
    n = node(monkeypatch, ['new'])
    n.take_fix(moved(0.012), 4.0)  # 다른 주차의 칸
    assert n.fix is None
    n.phase = 'PLAN'
    n.take_fix(moved(0.012), 5.0)  # 달리는 중이 아님
    assert n.fix is None and n.gear() is None
    n.phase = 'DRIVE'
    n.take_fix(moved(0.012), 5.0)
    assert n.fix.cx == pytest.approx(SLOT.cx + 0.012) and n.fix.side == SLOT.side
    assert n.gear() == 1


def test_a_slot_measured_farther_than_goal_tol_is_planned_again(monkeypatch):
    n = node(monkeypatch, ['new'])
    n.take_fix(moved(0.012), 5.0)
    n.refit()
    assert n.seen[0] == 'PLAN' and n.seen[-1] == 'READY'  # 서서 계획 -> 다시 출발
    ((start, slot),) = n.asked
    assert start == n.odom and slot.cx == pytest.approx(SLOT.cx + 0.012)
    assert n.gears == ['new'] and n.slot is slot and n.fix is None and n.refits == 1
    assert n.plan_t == 9.0  # 계획 뒤 새 odom 을 기다림 (plan_done)


def test_a_slot_within_goal_tol_or_no_fix_keeps_driving(monkeypatch):
    n = node(monkeypatch, ['new'])
    n.refit()  # 다시 잰 칸 없음
    n.take_fix(moved(TOL * 0.9), 5.0)
    n.refit()
    assert n.phase == 'DRIVE' and not n.asked and n.gears == OLD and n.slot is SLOT
    assert n.fix is None  # 본 값은 버리고 다음 것을 기다림


def test_a_failed_plan_keeps_the_slot_and_the_rest_of_the_first_path(monkeypatch):
    n = node(monkeypatch, None, k=2)
    n.take_fix(moved(0.012), 5.0)
    n.refit()
    assert n.phase == 'READY' and n.gears == ['g2'] and n.slot is SLOT
    assert any('kept the first one' in str(t) for t in n.seen)


def test_refit_stops_after_as_many_times_as_the_first_path_changes_gear(monkeypatch):
    n = node(monkeypatch, ['new'])
    for i in range(3):
        n.phase = 'DRIVE'
        n.take_fix(moved(0.012 * (i + 1)), 5.0)
        n.refit()
    assert len(n.asked) == 2 and n.refits == 2 and n.phase == 'DRIVE'


def test_a_stop_during_the_new_plan_drops_its_result(monkeypatch):
    n = node(monkeypatch, ['new'], during=lambda n: setattr(n, 'phase', 'STOP x'))
    n.take_fix(moved(0.012), 5.0)
    n.refit()
    assert n.phase == 'STOP x' and 'READY' not in n.seen and 'dropped' in n.seen
