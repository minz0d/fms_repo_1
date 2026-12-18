"""src/pinky_wall_parking_perception/pinky_wall_parking_perception/segment.py

직선 조각과 직선 맞춤

역할: 직선 조각 결과 (Segment) 와 점 묶음에 전체 최소제곱 (PCA) 으로 직선을 맞추는 fit_segment. (line_extraction.py
      에서 나눔, 파일 200 줄 규칙)
"""

# ==================== 표준 라이브러리 ======================
import math  # 각도 계산
from dataclasses import dataclass  # 기준값/결과 묶음

# ==================== 외부 라이브러리 ======================
import numpy as np  # 점 계산


# =========================================================
# 직선 조각 (결과)
# =========================================================
@dataclass
class Segment:
    start: np.ndarray  # 시작 끝점 (x, y), 직선 위로 투영
    end: np.ndarray  # 끝 끝점 (x, y), 직선 위로 투영
    center: np.ndarray  # 점들의 중심 (x, y)
    direction: np.ndarray  # 단위 방향 (start -> end)
    normal: np.ndarray  # 단위 법선 (방향을 왼쪽으로 90도)
    length: float  # 끝점 사이 길이 (m)
    rms: float  # 점 -> 직선 거리 제곱평균 (m)
    count: int  # 점 수

    @property
    def angle(self):
        """방향 각도 (rad, -pi ~ pi)."""
        return math.atan2(self.direction[1], self.direction[0])


# =========================================================
# 직선 맞춤 (전체 최소제곱, PCA)
# =========================================================
def fit_segment(points):
    """(N, 2) 점 -> Segment. 방향은 첫 점 -> 마지막 점 쪽으로 맞춤."""
    center = points.mean(axis=0)
    _, _, vt = np.linalg.svd(
        points - center, full_matrices=False
    )  # 가장 큰 분산 방향 = 직선 방향
    direction = vt[0]
    if np.dot(points[-1] - points[0], direction) < 0:  # 점 순서와 같은 방향
        direction = -direction
    normal = np.array([-direction[1], direction[0]])
    along = (points - center) @ direction  # 직선 방향 좌표
    across = (points - center) @ normal  # 직선과의 거리
    start = center + along.min() * direction
    end = center + along.max() * direction
    return Segment(
        start=start,
        end=end,
        center=center,
        direction=direction,
        normal=normal,
        length=float(along.max() - along.min()),
        rms=float(np.sqrt(np.mean(across**2))),
        count=len(points),
    )
