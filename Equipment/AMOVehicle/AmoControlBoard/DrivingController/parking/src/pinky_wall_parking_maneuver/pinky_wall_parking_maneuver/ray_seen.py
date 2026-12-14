"""src/pinky_wall_parking_maneuver/pinky_wall_parking_maneuver/ray_seen.py

라이다 빛이 지나간 곳 (본 빈 곳) 누적

역할: 스캔마다 라이다에서 각 점까지 빛이 지나간 격자를 센다. "물체 점이 없다" 는 못 봤을 수도 있으므로
      (기둥·다른 차에 가림), 빈 칸 판단은 빛이 그 자리를 실제로 지나간 횟수로 한다. ROS 미사용.
방법: 점유 격자 (occupancy.LidarView) 와 같은 격자 크기·장 수 기준 (cell, min_hits) 과 거리 (max_range).
      빛 = 라이다 -> 점 선분 (max_range 에서 자름) 을 격자 크기 간격으로 나눈 점, 점이 맞은 격자는 뺌
      (그 앞까지만 비어 있음). 스캔 한 장에서 같은 격자는 한 번만 셈
한계: 점이 안 돌아온 방향 (빛을 돌려보내지 않는 면, 너무 먼 곳) 은 지나갔다고 세지 않음 = 덜 본 쪽으로만 틀림
실행: 라이브러리 (perp_search_core 가 사용, perp_find 의 seen 으로 넘김)
"""

# --- 외부 라이브러리 ---------------------------------------------------------------
import numpy as np  # 점 배열


class RaySeen:
    """Count, per grid cell, the scans whose lidar rays passed through it."""

    def __init__(self, cell=0.01, max_range=1.2):
        self.cell, self.max_range, self.count = cell, max_range, {}

    def update(self, pts, sensor):
        """Add one scan: pts (Nx2) seen from the lidar at sensor (x, y)."""
        pts = np.atleast_2d(np.asarray(pts, dtype=float)).reshape(-1, 2)
        s = np.asarray(sensor, dtype=float)
        d = pts - s
        r = np.linalg.norm(d, axis=1)
        ok = r > self.cell
        d, r = d[ok] / r[ok, None], np.minimum(r[ok], self.max_range)
        if not len(r):
            return
        k = np.arange(int(self.max_range / self.cell)) * self.cell  # 빛 위 거리
        keep = k[None, :] < (r[:, None] - self.cell)  # 맞은 격자 앞까지
        xy = s + d[:, None, :] * k[None, :, None]
        keys = np.unique(np.floor(xy[keep] / self.cell).astype(int), axis=0)
        for key in map(tuple, keys.tolist()):
            self.count[key] = self.count.get(key, 0) + 1

    def seen(self, xy):
        """Return how many scans passed through the cell at xy (x, y)."""
        key = tuple(np.floor(np.asarray(xy, dtype=float) / self.cell).astype(int))
        return self.count.get(key, 0)
