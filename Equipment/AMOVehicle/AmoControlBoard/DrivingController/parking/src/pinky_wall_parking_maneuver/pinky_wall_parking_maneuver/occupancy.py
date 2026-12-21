"""src/pinky_wall_parking_maneuver/pinky_wall_parking_maneuver/occupancy.py

라이다로 본 것 누적: 물체가 있는 곳 (모양 무관)

역할: 스캔마다 받은 점 (고정 좌표, 예 odom) 을 모양과 관계없이 격자 (cell) 에 쌓아 "물체가 있는 곳" 을 기억한다.
      핑키·상자·블록·기둥을 구분하지 않는 규칙 하나 (12-13: 예전 원통 = 핑키 모양 맞춤은 큰 물체 모서리·기둥도 핑키로
      보고 그 둘레에 핑키 차체 상자를 둬서 차선까지 가렸음 -> 없앰). ROS 미사용.
방법: 점유 격자 (occupancy grid) 의 단순형. 스캔 한 장에서 같은 격자는 한 번만 세고, min_hits 장 이상에서 맞은 격자만
      물체로 인정 (잡음 한두 점 제외). 라이다에서 max_range 밖의 점은 쓰지 않음 (먼 벽은 칸 판단에 필요 없음).
      빈 곳을 지나간 광선으로 격자를 지우지는 않음 (탐색 주행은 몇 초, 물체는 서 있다고 봄).
      occluders = 물체 격자 중 로봇 앞쪽 것을 로봇 기준 상자 (격자 크기, 높이 tall) 로: 카메라 선 지도에서 물체와 그 뒤
      (가려진 바닥) 를 빼는 데 씀 (line_slot.occluder_mask). 물체 높이는 모르므로 화면 위 끝까지 가리는 값
한계: 라이다 스캔 높이 (바닥에서 약 125 mm) 보다 낮은 물체·부분 (예: 이웃 핑키의 라이다 아래 차체), 라이다 빛을
      돌려보내지 않는 면은 보이지 않음
실행: 라이브러리 (slot_search_node 가 사용, slot_fusion.fuse 의 occ 로 넘김)
"""

# --- 외부 라이브러리 ---------------------------------------------------------------
import numpy as np  # 점 배열


class LidarView:
    """Accumulate occupied cells (any shape) from scan points in a fixed frame."""

    def __init__(self, cell=0.01, min_hits=3, max_range=1.2):
        self.cell = cell
        self.min_hits = min_hits
        self.max_range = max_range
        self.count = {}  # 격자 -> 맞은 장 수

    def update(self, pts, sensor):
        """Add one scan: pts (Nx2) seen from the lidar at sensor (x, y)."""
        pts = np.atleast_2d(np.asarray(pts, dtype=float)).reshape(-1, 2)
        near = pts[
            np.linalg.norm(pts - np.asarray(sensor, dtype=float), axis=1)
            <= self.max_range
        ]
        for key in {tuple(k) for k in np.floor(near / self.cell).astype(int).tolist()}:
            self.count[key] = self.count.get(key, 0) + 1

    def occupied(self):
        """Return the centers (Nx2) of cells hit in at least min_hits scans."""
        keys = [k for k, n in self.count.items() if n >= self.min_hits]
        return (
            (np.array(keys, dtype=float) + 0.5) * self.cell
            if keys
            else np.zeros((0, 2))
        )

    def occluders(self, pose, tall=1.0):
        """Return boxes (x, y, yaw, hl, hw, height) in the robot frame at pose for
        occupied cells ahead of the robot.
        """
        occ = self.occupied() - pose[:2]
        (c, s) = (np.cos(pose[2]), np.sin(pose[2]))
        half = self.cell / 2
        x, y = occ @ (c, s), occ @ (-s, c)  # 로봇 기준 (앞, 왼쪽)
        return [
            (float(a), float(b), -pose[2], half, half, tall)
            for a, b in zip(x, y, strict=False)
            if a > 0.0
        ]
