"""src/pinky_wall_parking_maneuver/pinky_wall_parking_maneuver/lot_free_corner.py

화살표 한 바퀴 (lot_free): 머리가 화면 밖이어도 모서리와 꺾인 선으로 꺾음 화살표를 모음

역할: LotFree 가 상속 (LotDrive 의 속성을 씀). ROS 미사용. 배경·판단 = free_corner (12-16 실물
      arrowchk_peek_x2_3, 사용자 12-16 승인 "모서리와 꺾인 선으로 화살표 확정").
방법: - 화살표 노드가 푼 영상마다 (see_floor): 칸 줄 엿보기 (see_lines) 에 넘긴 뒤, 화살표를 모으는 곧은
        구간이면 그 장의 바닥 선에서 모서리 (free_corner.corner_mark) 를 찾음
      - 모서리 = 꼬리, 꺾인 쪽 = 방향. 지도 꺾음 화살표 가운데 그 길이로 머리를 놓았을 때 자리·방향 짝 범위
        (lot_arrow.match) 에 드는 것이 있어야 씀 (칸 선 모서리는 여기서 걸러짐). 방향은 본 것, 지도에서는
        화살표 길이만 가져옴 (머리 자리 = 모을 자리, 지도 자세 고치기)
      - 그 한 장을 머리로 본 화살표와 같은 묶음 (lot_free.free_on) 에 넣음: 확정 장 수·허용 그대로.
        같은 영상에서 머리로도 봤으면 (화살표 노드가 화살표를 먼저 보냄) 넣지 않음 (한 영상 = 한 장)
실행: 라이브러리 (lot_free, lot_eyes, test_free_corner)
"""

# --- 외부 라이브러리 ---------------------------------------------------------------
import numpy as np  # 벡터

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.free_corner import corner_mark  # 한 장의 모서리
from pinky_wall_parking_maneuver.lot_arrow import (
    gates,  # 짝 범위
    known_arrows,  # 지도 화살표
    match,  # 지도 화살표 짝
)


class LotFreeCorner:
    """Turn arrows seen by their corner (mixin of LotFree)."""

    def see_floor(self, segs, robot, t=None, short=None):
        """Floor lines of one image (odom) at odom pose robot, image time t, short =
        the shortest line the fit finds (m): the rows beside the line (peek), then a
        turn arrow by its corner.
        """
        self.see_lines(segs, robot)
        if self.free is None or short is None or self.fmode != 'arrow':
            return
        if not self.free_gather() or (t is not None and t == self.flast):
            return  # 모으는 구간 아님, 또는 이 영상은 머리로 이미 봄
        known = known_arrows(self.lot)
        mark = corner_mark(segs, *self.fline, gates(known)[1], short)
        if mark is None:
            return
        tail, v = mark
        for name, line in known.items():
            head = tail + v * float(np.linalg.norm(line[1] - line[0]))
            seen = np.array([self.to_map((*q, 0.0))[:2] for q in (tail, head)])
            if match(seen, known)[0] == name:
                return self.free_on(tail, head, robot, t)
