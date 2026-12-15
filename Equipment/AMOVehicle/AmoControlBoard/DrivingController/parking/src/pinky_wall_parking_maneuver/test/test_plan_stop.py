"""src/pinky_wall_parking_maneuver/test/test_plan_stop.py

계획 스레드와 멈춤 시험

역할: 계획 중에 멈춤이 선언되면 계획 결과가 단계를 덮어쓰지 않는지 (평행·직각 공용 ParallelState.plan_done),
      계획 중에는 odom 끊김을 판정하지 않고 계획 뒤 새 odom 이 있어야 출발하는지 (odom_lost, odom_fresh) 확인.
실행: pytest (colcon test)
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
from types import SimpleNamespace  # 가짜 노드

# --- 외부 라이브러리 ---------------------------------------------------------------
import pytest  # 경우 나열

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.parallel_state import ParallelState  # 시험 대상
from pinky_wall_parking_maneuver.parallel_steps import ParallelSteps  # 평행 계획
from pinky_wall_parking_maneuver.perp_steps import PerpSteps  # 직각 계획
from pinky_wall_parking_maneuver.slot_parallel import SlotParams  # 칸 파라미터

PAR, PERP = (
    'pinky_wall_parking_maneuver.parallel_steps',
    'pinky_wall_parking_maneuver.perp_steps',
)


def fake(phase='PLAN', now=10.0, odom_t=0.0, plan_t=0.0):
    """Return a fake node with the ParallelState methods and a phase log."""
    logs = SimpleNamespace(info=lambda t: None, warn=lambda t: None)
    node = SimpleNamespace(
        phase=phase,
        seen=[],
        t0=1.0,
        gears=None,
        odom_t=odom_t,
        plan_t=plan_t,
        odom=(0.0, 0.0, 0.0),
        slot=None,
        sp=SlotParams(keep_lines=True),
        cp=None,
        op=None,
        p={'settle': 0.0, 'odom_timeout': 0.5},
        now=lambda: now,
        get_logger=lambda: logs,
        get_name=lambda: 'slot_parallel',
        get_parameter=lambda name: SimpleNamespace(value=False),
    )
    node.set_phase = lambda ph: (setattr(node, 'phase', ph), node.seen.append(ph))
    for name in ('plan_done', 'odom_lost', 'odom_fresh', 'test_drop'):
        setattr(node, name, getattr(ParallelState, name).__get__(node))
    return node


def plan_with(monkeypatch, kind, during):
    """Run the plan thread body of kind on a fake node; during(node) runs inside the
    planner (= what happens while the plan thread works). Return the node.
    """
    node = fake()

    def planner(*a, **k):
        during(node)
        return ['g']

    if kind == 'par':
        monkeypatch.setattr(f'{PAR}.neighbor_boxes', lambda occ, s, sp: ([], []))
        monkeypatch.setattr(f'{PAR}.plan_inside', lambda *a: [])
        monkeypatch.setattr(f'{PAR}.plan_area', lambda *a: None)
        monkeypatch.setattr(f'{PAR}.plan_slot_parallel', planner)
        node.plan_from = lambda *a: ParallelSteps.plan_from(node, *a)
        ParallelSteps.plan(node, [])
    else:
        monkeypatch.setattr(f'{PERP}.plan_perp', planner)
        PerpSteps.plan(node, [])
    return node


@pytest.mark.parametrize('kind', ['par', 'perp'])
def test_plan_result_taken_while_planning(monkeypatch, kind):
    node = plan_with(monkeypatch, kind, lambda n: None)
    assert node.seen == ['READY'] and node.plan_t == 10.0


@pytest.mark.parametrize('kind', ['par', 'perp'])
def test_stop_during_plan_stays_stopped(monkeypatch, kind):
    node = plan_with(monkeypatch, kind, lambda n: n.set_phase('STOP odom timeout'))
    assert node.phase == 'STOP odom timeout' and 'READY' not in node.seen


@pytest.mark.parametrize('kind', ['par', 'perp'])
def test_old_plan_dropped_after_new_start(monkeypatch, kind):
    node = plan_with(monkeypatch, kind, lambda n: setattr(n, 't0', 2.0))
    assert node.phase == 'PLAN' and node.seen == []  # 새 주차의 계획이 정함


def test_plan_fail_reported():
    node = fake()
    node.plan_done(1.0)
    assert node.seen == ['FAIL no path']


@pytest.mark.parametrize(
    'phase, odom_t, plan_t, lost',
    [
        ('PLAN', 0.0, 0.0, False),  # 계획 중 = 판정 안 함 (로봇 정지)
        ('OBSERVE', 9.4, 0.0, True),
        ('DRIVE', 9.4, 5.0, True),  # 주행 중 0.6 s 끊김
        ('DRIVE', 9.8, 5.0, False),
        ('READY', 7.0, 9.8, False),  # 계획 끝 0.2 s 뒤, 새 odom 기다리는 중
        ('READY', 7.0, 9.4, True),  # 계획 끝 0.6 s 뒤에도 새 odom 없음
        ('DONE', 0.0, 0.0, False),
    ],
)
def test_odom_lost(phase, odom_t, plan_t, lost):
    assert fake(phase, 10.0, odom_t, plan_t).odom_lost() is lost


def test_drive_needs_odom_after_plan():
    assert not fake('READY', 10.0, 9.7, 9.8).odom_fresh()
    assert fake('READY', 10.0, 9.9, 9.8).odom_fresh()
