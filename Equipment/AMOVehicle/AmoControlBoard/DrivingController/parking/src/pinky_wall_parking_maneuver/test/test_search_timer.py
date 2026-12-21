"""src/pinky_wall_parking_maneuver/test/test_search_timer.py

탐색 노드 판단 주기 (on_timer) 가 영상 줄이 바빠도 건너뛰지 않는지 시험

역할: 12-15 메인 PC 평행 A 는 영상 줄이 lock 을 거의 늘 잡아 판단 주기가 max_dist (1.21 m) 검사를 건너뛰고
      1.58 m 를 가서 줄 끝을 지나감. 이제 매 주기 보고, 바꿀 때만 그 장이 끝나길 기다린다.
시험: 평행 = 바빠도 max_dist 에서 END / 직각 = 바빠도 줄 끝 END, 확정이면 넘김
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import threading  # 바쁜 영상 줄
import time  # 기다림
from types import SimpleNamespace as NS  # 가짜 주차 계산

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.perp_search_node import PerpSearchNode  # 시험 대상
from pinky_wall_parking_maneuver.slot_search_node import SlotSearchNode  # 시험 대상


def busy(lock, hold=0.15):
    """Hold lock on another line for hold s (the image line is processing)."""
    ready = threading.Event()

    def run():
        with lock:
            ready.set()
            time.sleep(hold)

    th = threading.Thread(target=run)
    th.start()
    ready.wait()
    return th


class Timer:
    def __init__(self, phase='CRUISE', end=None):
        self.phase, self.lock, self.out = phase, threading.Lock(), []
        self.odom, self.start = (1.3, 0.0, 0.0), (0.0, 0.0, 0.0)
        self.origin = self.start  # max_dist 기준 (첫 출발)
        self.p = {'max_dist': 1.21, 'cruise_v': 0.03}
        keep = NS(turn=lambda pose: 0.0)
        self.core = NS(end=end, row_done=False, keep=keep)
        self.cmd_pub = NS(publish=self.out.append)

    def fail(self, reason, phase='FAIL'):
        self.out.append((reason, phase))
        self.phase = phase

    def confirmed(self):
        self.phase = 'DONE'


def test_slot_timer_stops_past_max_dist_while_image_busy():
    n = Timer()  # 출발에서 1.3 m > max_dist 1.21
    th = busy(n.lock)
    SlotSearchNode.on_timer(n)  # 그 장이 끝난 뒤 멈춤 (건너뛰지 않음)
    th.join()
    assert n.phase == 'END'
    assert n.out == [('max_dist 1.21 m: no slot confirmed', 'END')]


def test_perp_timer_row_end_and_handoff_while_image_busy():
    n = Timer(end='row end')
    th = busy(n.lock)
    PerpSearchNode.on_timer(n)
    th.join()
    assert n.out == [('row end', 'END')]
    n = Timer(phase='STOP')
    th = busy(n.lock)
    PerpSearchNode.on_timer(n)
    th.join()
    assert n.phase == 'DONE'
