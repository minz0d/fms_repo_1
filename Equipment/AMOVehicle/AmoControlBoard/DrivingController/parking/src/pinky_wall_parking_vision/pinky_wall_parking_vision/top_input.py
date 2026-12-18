"""src/pinky_wall_parking_vision/pinky_wall_parking_vision/top_input.py

위에서 본 바닥 그림 만들기 (선 뽑기 입력)

역할: 왜곡을 편 앞 카메라 영상을 바닥 격자 (line_slot.top_view) 의 회색조 그림으로 옮기고, 화면 안 바닥 칸과
      이웃 차가 가린 칸을 같이 낸다. 룰 선 뽑기 (line_extract.line_top) 와 학습 선 모델 (tools/learn/slot)
      이 같은 입력을 쓰도록 한 곳에 둠. ROS 미사용.
실행: 라이브러리 (line_extract.line_top, tools/learn/slot 에서 호출)
"""

# --- 외부 라이브러리 ---------------------------------------------------------------
import cv2  # 색 변환
import numpy as np  # 배열

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_vision.line_slot import top_view  # 바닥 역투영


def top_gray(rgb, occ, cam, lp):
    """Return (gray top view uint8, seen cells bool, neighbor-car cells bool) of one
    rectified RGB image; occ = pixels covered by neighbor cars.
    """
    gray = top_view(cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY), cam, lp)
    seen = top_view(np.full(occ.shape, 255, np.uint8), cam, lp) > 0  # 화면 안 바닥 칸
    cars = top_view(occ, cam, lp) > 0  # 이웃 차 칸
    return gray, seen, cars
