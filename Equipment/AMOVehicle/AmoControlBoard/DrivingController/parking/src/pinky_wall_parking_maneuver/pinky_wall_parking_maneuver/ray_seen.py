"""src/pinky_wall_parking_maneuver/pinky_wall_parking_maneuver/ray_seen.py

라이다 빛이 지나간 곳 (본 빈 곳) 누적

역할: 스캔마다 라이다에서 각 점까지 빛이 지나간 격자를 센다. "물체 점이 없다" 는 못 봤을 수도 있으므로
      (기둥·다른 차에 가림), 빈 칸 판단은 빛이 그 자리를 실제로 지나간 횟수로 한다. ROS 미사용.
방법: 점유 격자 (occupancy.LidarView) 와 같은 격자 크기·장 수 기준 (cell, min_hits) 과 거리 (max_range).
      빛 = 라이다 -> 점 선분 (max_range 에서 자름) 을 격자 크기 간격으로 나눈 점, 점이 맞은 격자는 뺌
      (그 앞까지만 비어 있음). 스캔 한 장에서 같은 격자는 한 번만 셈. 센 값은 넓어지는 배열 (grid,
      lo = 첫 격자 번호) 에 둠 (12-14 젯슨: 격자 줄 정렬 (np.unique axis=0) 이 한 장 64 ms 중 대부분)
한계: 점이 안 돌아온 방향 (빛을 돌려보내지 않는 면, 너무 먼 곳) 은 지나갔다고 세지 않음 = 덜 본 쪽으로만 틀림
실행: 라이브러리 (perp_search_core 가 사용, perp_find 의 seen 으로 넘김)
"""

# --- 외부 라이브러리 ---------------------------------------------------------------
import numpy as np  # 점 배열


class RaySeen:
    """Count, per grid cell, the scans whose lidar rays passed through it."""

    def __init__(self, cell=0.01, max_range=1.2):
        self.cell, self.max_range = cell, max_range
        self.grid, self.lo = np.zeros((0, 0), dtype=np.int32), np.zeros(2, dtype=int)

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
        keys = np.floor(xy[keep] / self.cell).astype(int)
        if not len(keys):
            return
        lo, hi = keys.min(axis=0), keys.max(axis=0) + 1
        mask = np.zeros(hi - lo, dtype=bool)  # 이 스캔이 지나간 격자 (같은 격자 한 번)
        mask[keys[:, 0] - lo[0], keys[:, 1] - lo[1]] = True
        self.cover(lo, hi)
        a, b = lo - self.lo, hi - self.lo
        self.grid[a[0] : b[0], a[1] : b[1]] += mask

    def cover(self, lo, hi):
        """Grow the count grid so that it covers cells lo .. hi - 1."""
        top = self.lo + self.grid.shape
        if self.grid.size and (lo >= self.lo).all() and (hi <= top).all():
            return
        new_lo = np.minimum(lo, self.lo) if self.grid.size else lo
        new_hi = np.maximum(hi, top) if self.grid.size else hi
        grid = np.zeros(new_hi - new_lo, dtype=np.int32)
        a = self.lo - new_lo
        grid[a[0] : a[0] + self.grid.shape[0], a[1] : a[1] + self.grid.shape[1]] = (
            self.grid
        )
        self.grid, self.lo = grid, new_lo

    def seen(self, xy):
        """Return how many scans passed through the cell at xy (x, y)."""
        i = np.floor(np.asarray(xy, dtype=float) / self.cell).astype(int) - self.lo
        if (i < 0).any() or (i >= self.grid.shape).any():
            return 0
        return int(self.grid[i[0], i[1]])
