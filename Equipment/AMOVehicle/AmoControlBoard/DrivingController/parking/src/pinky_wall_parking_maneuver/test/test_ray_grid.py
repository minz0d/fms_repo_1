"""src/pinky_wall_parking_maneuver/test/test_ray_grid.py

빛이 지나간 곳 (ray_seen) 의 센 값이 예전 방식 (격자마다 사전) 과 같은지 시험

역할: 움직이는 라이다에서 여러 스캔 (먼 점, max_range 밖 점, 아주 가까운 점 섞음) 을 넣고, 모든 격자의
      센 값이 예전 계산과 같고 그 밖 격자는 0 인지 본다 (12-14 배열로 바꿈 = 계산 결과는 그대로).
실행: cd ~/pinky_wall_parking && python3 -m pytest -q
        src/pinky_wall_parking_maneuver/test/test_ray_grid.py
"""

# --- 외부 라이브러리 ---------------------------------------------------------------
import numpy as np  # 점
from pinky_wall_parking_maneuver.ray_seen import RaySeen  # 시험 대상


def old_update(count, pts, sensor, cell=0.01, max_range=1.2):
    """Count like the previous RaySeen.update (dict per cell), kept as the reference."""
    pts = np.atleast_2d(np.asarray(pts, dtype=float)).reshape(-1, 2)
    s = np.asarray(sensor, dtype=float)
    d = pts - s
    r = np.linalg.norm(d, axis=1)
    ok = r > cell
    d, r = d[ok] / r[ok, None], np.minimum(r[ok], max_range)
    if not len(r):
        return
    k = np.arange(int(max_range / cell)) * cell
    keep = k[None, :] < (r[:, None] - cell)
    xy = s + d[:, None, :] * k[None, :, None]
    keys = np.unique(np.floor(xy[keep] / cell).astype(int), axis=0)
    for key in map(tuple, keys.tolist()):
        count[key] = count.get(key, 0) + 1


def scans(n=12, seed=3):
    """Yield (pts, sensor) of a lidar moving 0.5 m with random ranges."""
    rng = np.random.default_rng(seed)
    for i in range(n):
        sensor = (0.04 * i - 0.2, -0.03 + 0.005 * i)
        a = np.linspace(-np.pi, np.pi, 360, endpoint=False)
        r = rng.uniform(0.005, 2.0, len(a))  # 가까움·max_range 밖 섞음
        yield np.column_stack([np.cos(a), np.sin(a)]) * r[:, None] + sensor, sensor


def test_same_counts_as_dict():
    rays, count = RaySeen(), {}
    for pts, sensor in scans():
        rays.update(pts, sensor)
        old_update(count, pts, sensor)
    assert count  # 시험 자료가 비지 않음
    for key, n in count.items():
        assert rays.seen(((key[0] + 0.5) * 0.01, (key[1] + 0.5) * 0.01)) == n
    assert int(rays.grid.sum()) == sum(count.values())  # 그 밖 격자는 0


def test_outside_and_empty():
    rays = RaySeen()
    assert rays.seen((0.3, 0.3)) == 0  # 아직 스캔 없음
    rays.update([(0.001, 0.0)], (0.0, 0.0))  # 너무 가까운 점만 = 셀 것 없음
    assert rays.seen((0.0, 0.0)) == 0
    rays.update([(0.5, 0.0)], (0.0, 0.0))
    assert rays.seen((0.25, 0.005)) == 1
    assert rays.seen((-5.0, 9.0)) == 0  # 배열 밖
