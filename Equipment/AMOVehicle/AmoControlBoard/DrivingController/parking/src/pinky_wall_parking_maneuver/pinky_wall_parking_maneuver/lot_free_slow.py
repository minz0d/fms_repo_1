"""src/pinky_wall_parking_maneuver/pinky_wall_parking_maneuver/lot_free_slow.py

화살표 한 바퀴 (lot_free): 화살표를 보면 보이는 거리 안에 k 장이 나오도록 느리게

역할: LotFree 가 상속 (LotDrive 의 속성을 씀). ROS 미사용.
      12-16 실물 arrowchk_free_x2_1: 둘째 꺾음 화살표는 3.2 cm 창에 2 장, 출구는 8.8 cm 창에 5 장만 봐서
      (확정 6 장) 지도 대비책으로 감. 그래서 모으는 중인 화살표를 볼 때마다 속도 한도를 다시 정함
      (사용자 12-16 승인 "첫 장 보면 느리게").
방법: - 한도 = 남은 보이는 거리 (화살표 노드의 left, arrow_view) / ((남은 장 수 + 1) x 영상 간격),
        남은 장 수 = 머리가 맞는 묶음 (free_geom.agreeing) 에 모자란 장,
        탐색 속도보다 빠르지 않게. 영상 간격 = 최근 같은 화살표를 연달아 본 장 사이 간격 (k 개) 중 가장 긴 것
        (실측). + 1 = 첫 장이 영상 간격 안 어디에 떨어질지 모름. 새 숫자 없음 (k = 확정 장 수).
      - 간격을 아직 못 쟀으면 (첫 화살표 = 입구) 느리게 하지 않음.
      - (v, w) 를 같은 비율로 줄임 (같은 곡률 = 같은 길). 한도는 확정, 구간 끝, 대비책, 또는 로봇이 보이는
        끝 (본 자리 + 방향 x left) 을 지나면 풂.
실행: 라이브러리 (lot_free, test_lot_free_slow)
"""

# --- 외부 라이브러리 ---------------------------------------------------------------
import numpy as np  # 벡터

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.free_geom import unit  # 방향 벡터
from pinky_wall_parking_maneuver.lot_base import rnd  # 기록 반올림


class LotFreeSlow:
    """Slow down inside an arrow's view (mixin of LotFree)."""

    fslow = None  # (속도 한도 m/s, 보이는 끝 (2,), 방향 (2,)), None = 한도 없음
    fgap = ()  # 최근 같은 화살표 연달아 본 장 사이 간격 (s)
    flast = None  # 지금 모으는 화살표를 마지막으로 본 영상 시각

    def slow_seen(self, robot, t, left, have):
        """One more sighting of the arrow being gathered (already in self.fhits) at
        odom pose robot, image time t, view left ahead (m), have = sightings that agree
        (free_geom.agreeing): set the speed limit.
        """
        if t is None:
            return
        k = self.free[0]
        if self.flast is not None:
            self.fgap = (*self.fgap, t - self.flast)[-k:]
        self.flast = t
        need = k - have
        if left is None or not self.fgap or need <= 0:
            return
        gap = max(self.fgap)
        v = min(self.cruise, left / ((need + 1) * gap))
        u = unit(robot[2])
        self.fslow = (v, np.asarray(robot[:2], float) + u * left, u)
        self.record('free_slow', v=rnd(v), left=rnd(left), gap=rnd(gap), need=need)

    def slow_clear(self):
        self.fslow, self.flast = None, None

    def slow_cmd(self, odom, v, w):
        """Return (v, w) scaled down to the speed limit (same curvature)."""
        if self.fslow is None:
            return v, w
        lim, end, u = self.fslow
        if float(u @ (np.asarray(odom[:2], float) - end)) >= 0.0:  # 보이는 끝 지남
            self.slow_clear()
            return v, w
        scale = min(1.0, lim / abs(v)) if v else 1.0
        return v * scale, w * scale
