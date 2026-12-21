"""src/pinky_wall_parking_maneuver/test/test_unseen_ends.py

덜 본 칸 끝 (row_end.end_states 'unseen') 과 그 끝 상자 없이 다시 계획하기 시험

역할: test_open_ends 와 같은 칠한 선 지도에서 확인한다.
      - 끝 너머를 다 봤으면 open, 선이 이어지면 near, 덜 봤으면 unseen
      - unseen 끝은 goal_size z 비트 (4 뒤, 8 앞) 로 주차 노드에 감
      - 계획이 실패하고 unseen 끝이 있으면 그 끝 상자 없이 한 번 더 계획 (ParallelSteps.plan),
        unseen 끝이 없으면 다시 하지 않음
실행: cd ~/pinky_wall_parking && python3 -m pytest -q
        src/pinky_wall_parking_maneuver/test/test_unseen_ends.py
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
from types import SimpleNamespace  # 가짜 노드

# --- ROS 2 -------------------------------------------------------------------------
from builtin_interfaces.msg import Time  # 메시지 시각

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.parallel_steps import ParallelSteps  # 시험 대상
from pinky_wall_parking_maneuver.row_end import end_states  # 시험 대상
from pinky_wall_parking_maneuver.slot_goal import (
    GoalInbox,
    GoalSender,
    bits_of,
    ends_of,
    unseen_of,
)
from pinky_wall_parking_maneuver.slot_parallel import SlotParams
from test_open_ends import FP, SLOT_Y, X0, L, Wire, paint  # 같은 칠한 지도 (시험 폴더)

STEPS = 'pinky_wall_parking_maneuver.parallel_steps'  # 바꿔 끼울 모듈


def states(k, seen_from=0.0):
    """Return end_states for slot k (0 = first from X0) with the robot at x 0.6."""
    lm = paint(seen_from)
    slot = (X0 + L * (k + 0.5), SLOT_Y, 0.0)
    return end_states(lm.lines(), (0.6, 0.0, 0.0), FP, lm, slot, L)


def test_three_states():
    assert states(0) == {-1: 'open', 1: 'near'}
    assert states(1) == {-1: 'near', 1: 'near'}
    assert states(0, seen_from=0.24) == {-1: 'unseen', 1: 'near'}  # 15 mm 만 봄


def test_unseen_bits_travel_with_goal():
    for e, u in (((), ()), ((1,), (-1,)), ((), (-1, 1)), ((-1,), (1,))):
        b = bits_of(e, u)
        assert ends_of(b) == e and unseen_of(float(b)) == u
    wire, got = Wire(), []
    box = GoalInbox(wire, lambda pose, t: got.append(t))
    GoalSender(wire).send(
        (0.5, -0.2, 0.0), (0.23, 0.12), Time(sec=1), ends=(1,), unseen=(-1,)
    )
    assert box.ends[got[-1]] == (1,) and box.unseen[got[-1]] == (-1,)


def run_plan(monkeypatch, unseen):
    """Run ParallelSteps.plan on a fake node whose planner works only without the
    rear (-1) box; return (gears, open ends after, planner calls).
    """
    calls = []

    def planner(start, slot, nbs, area, cp, op, sp, why=None, inside=None):
        calls.append(sp.open_ends)
        why['reason'] = 'outside not found'
        return ['g'] if -1 in sp.open_ends else None

    monkeypatch.setattr(f'{STEPS}.neighbor_boxes', lambda occ, s, sp: ([], []))
    monkeypatch.setattr(f'{STEPS}.plan_inside', lambda *a: [])
    monkeypatch.setattr(f'{STEPS}.plan_area', lambda *a: None)
    monkeypatch.setattr(f'{STEPS}.plan_slot_parallel', planner)
    logs = SimpleNamespace(info=lambda text: None)
    node = SimpleNamespace(
        slot=None,
        sp=SlotParams(keep_lines=True, unseen_ends=unseen),
        p={'settle': 0.0},
        t0=0.0,
        odom=(0.0, 0.0, 0.0),
        cp=None,
        op=None,
        now=lambda: 0.0,
        get_logger=lambda: logs,
        plan_done=lambda job, reason=None: calls.append(
            'READY' if node.gears else 'FAIL'
        ),
        test_drop=lambda gears, why: gears,
    )
    node.plan_from = lambda *a: ParallelSteps.plan_from(node, *a)
    ParallelSteps.plan(node, [])
    return node.gears, node.sp.open_ends, calls


def test_plan_again_without_unseen_box(monkeypatch):
    gears, ends, calls = run_plan(monkeypatch, (-1,))
    assert gears == ['g'] and ends == (-1,) and calls == [(), (-1,), 'READY']


def test_no_second_plan_without_unseen_end(monkeypatch):
    gears, ends, calls = run_plan(monkeypatch, ())
    assert gears is None and ends == () and calls == [(), 'FAIL']
