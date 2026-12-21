"""src/pinky_wall_parking_maneuver/test/test_search_threads.py

탐색 노드가 실행 줄 1 개로 도는지 시험

역할: 12-15 메인 PC 에서 실행 줄 2 개 (영상 줄 + 센서 줄) 는 영상 처리를 초당 3.9 -> 0.9~1.9 장으로 줄여
      직각 칸 확정에 실패함 (search_inputs 머리말). 탐색 노드 main 이 실행 줄 수를 다시 늘리지 않게 지킨다.
시험: slot_search_node / perp_search_node 의 main 이 run 에 넘기는 실행 줄 수 = 1 (기본)
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import inspect  # run 기본값

# --- 이 패키지 ---------------------------------------------------------------------
import pinky_wall_parking_maneuver.perp_search_node as perp_node  # 시험 대상
import pinky_wall_parking_maneuver.slot_search_node as slot_node  # 시험 대상
from pinky_wall_parking_maneuver.ros_helpers import run  # 실행 줄 기본값


def threads_of(mod, monkeypatch):
    """Return the executor threads the main of node module mod passes to run."""
    got = {}
    monkeypatch.setattr(mod, 'run', lambda make, args=None, **kw: got.update(kw))
    mod.main()
    return got.get('threads', inspect.signature(run).parameters['threads'].default)


def test_slot_search_runs_one_line(monkeypatch):
    assert threads_of(slot_node, monkeypatch) == 1


def test_perp_search_runs_one_line(monkeypatch):
    assert threads_of(perp_node, monkeypatch) == 1
