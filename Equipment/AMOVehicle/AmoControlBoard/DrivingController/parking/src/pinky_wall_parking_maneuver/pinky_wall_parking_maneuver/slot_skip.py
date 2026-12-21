"""src/pinky_wall_parking_maneuver/pinky_wall_parking_maneuver/slot_skip.py

주차 경로 계획이 실패한 칸을 건너뛰고 같은 줄에서 다른 빈 칸 찾기

역할: 칸을 확정해 넘긴 뒤 주차 노드가 경로를 못 만들면 (NO_PATH, parallel_state.plan_done) 로봇은 아직 칸 앞에
      서 있다 (계획은 멈춘 자리에서 함). 그때 멈추지 않고 (FAIL) 같은 줄 탐색을 그 자리부터 다시 시작한다
      (LotSkip.next_slot, lot_drive 가 상속). 탐색 노드는 다시 시작할 때 지난번에 넘긴 칸 (GoalSender.last)
      을 건너뛸 칸으로 기억하고 (search_inputs.take_skip), 그 칸 중심이 후보 칸 사각형 안이면 그 후보는 고르지
      않는다 (covers: 이웃 칸 중심은 칸 크기만큼 떨어져 사각형 밖 = 새 숫자 없음). 줄 끝까지 없으면 예전처럼
      U 턴 -> 다음 줄. 그대로 FAIL: 3a (지도 정답 칸, 탐색 없음), 정렬 실패 (FAIL align ...) 와 멈춤
      (STOP ...) = 칸 안·들어가는 중일 수 있음.
      실패 이유 (plan_why, 직각 Hybrid A*): start blocked = 멈춘 자세가 이미 옆 칸 금지 구역·물체에 걸침
      (칸은 멀쩡할 수 있음, 12-15 젯슨 rear_1), slot blocked = 칸 안 목표 자세나 칸 앞 마지막 직진 구간이 막힘,
      no way = 그 칸까지 갈 길이 없음, search limit = 노드·시간 한도. 모두 다른 칸으로 감 (12-15 사용자 결정),
      이유는 로그·판단 기록에 남김
실행: 라이브러리 (lot_drive, perp_park, parallel_state, search_inputs, 탐색 계산)
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import math  # 칸 좌표

NO_PATH = 'FAIL no path'  # 주차 노드의 계획 실패 상태 글 (앞부분)


def plan_why(planner, start):
    """Return why the Hybrid A* planner found no path from start (file header)."""
    if not planner.free(start):
        return 'start blocked'
    if getattr(planner, 'grid', None) is None:  # 목표·마지막 직진 검사에서 멈춤
        return 'slot blocked'
    hp = planner.hp
    return 'search limit' if planner.expanded >= hp.max_nodes else 'no way'


def covers(cand, skips, along, across):
    """Return True if one of the skipped slot centers (x, y, ...) lies inside the
    candidate slot rectangle (along its yaw x across, same frame).
    """
    c, s = math.cos(cand.yaw), math.sin(cand.yaw)
    for x, y, *_ in skips:
        dx, dy = x - cand.cx, y - cand.cy
        if abs(c * dx + s * dy) < along / 2 and abs(-s * dx + c * dy) < across / 2:
            return True
    return False


class LotSkip:
    """Look for another slot after a plan failure (mixin of LotBase)."""

    def next_slot(self, text):
        """Search the same row again from here: the parking node could not plan the
        slot (text = its state); the search node skips that slot (file header).
        """
        rec = {
            'name': 'after_plan_fail',
            'options': ['next_slot', 'stop'],
            'choice': 'next_slot',
            'rule': f'{self.state}: {text}',
        }
        if self.state == 'PAR_PARK':  # 평행: 탐색 노드가 차선을 따라 다시 달림
            self.calls.append('slot_search/start')
            return self.go('PAR_SEARCH', 'search_again', decision=rec)
        if not self.search:  # 3a: 지도 정답 칸 하나뿐 (탐색 없음)
            return self.go('FAIL', 'fail', reason=f'{self.state}: {text}')
        self.start_search(self.to_odom(self.pose), decision=rec, end_ok=True)
