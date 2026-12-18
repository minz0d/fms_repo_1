"""src/pinky_wall_parking_vision/pinky_wall_parking_vision/line_model.py

학습한 선 픽셀 모델로 선 칸 고르기 (룰 line_extract.line_top 자리에 바꿔 끼움)

역할: 위에서 본 바닥 그림 (top_input.top_gray) 을 모델 입력 (회색 0~1 + 가려짐, 크기를 배수로 채움) 으로 만들고
      (to_input: 학습 도구 tools/learn/slot 도 같은 함수를 씀), ONNX 모델을 OpenCV 로 돌려 선 칸 마스크를 낸다
      (LineModel: line_top 과 같은 인자·같은 출력이라 LineMap(extract=...) 에 그대로 끼움). 선 판정 기준값과
      크기 배수·입력 격자 크기는 모델 옆의 json (tools/learn/slot/seg_eval.py 가 씀) 에서 읽는다
      (격자가 다른 카메라 = 시뮬은 잘라 / 채워 맞춤). ROS 미사용.
실행: 라이브러리 (search_core 가 파라미터 line_model 이 있을 때 만듦, tools/learn/slot 에서 호출)
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import json  # 모델 옆 설정
import math  # 기준값 -> 점수
import os  # 경로

# --- 외부 라이브러리 ---------------------------------------------------------------
import cv2  # ONNX 실행
import numpy as np  # 배열

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_vision.top_input import top_gray  # 바닥 그림


def pad_to(a, mult, value):
    """Return the last two axes of a padded (bottom / right) up to multiples of mult."""
    h, w = a.shape[-2:]
    pad = [(0, 0)] * (a.ndim - 2) + [(0, -h % mult), (0, -w % mult)]
    return np.pad(a, pad, constant_values=value)


def to_input(gray, hidden, mult):
    """Return the float32 model input (..., 2, H', W'): gray 0..1 (0 where hidden),
    hidden 0/1; padded cells count as hidden.
    """
    g = np.where(hidden, 0.0, gray / float(np.iinfo(np.uint8).max))  # 0~1
    x = np.stack([pad_to(g, mult, 0.0), pad_to(hidden * 1.0, mult, 1.0)], axis=-3)
    return x.astype(np.float32)


def fit(a, shape, value):
    """Return the last two axes of a cut or padded (bottom / right, value) to shape."""
    a = a[..., : shape[0], : shape[1]]
    h, w = a.shape[-2:]
    pad = [(0, 0)] * (a.ndim - 2) + [(0, shape[0] - h), (0, shape[1] - w)]
    return np.pad(a, pad, constant_values=value)


def side_file(path):
    """Return the path of the json beside the model file (thr, mult, shape)."""
    return os.path.splitext(path)[0] + '.json'


class LineModel:
    """Line-cell picker using a trained ONNX model; call like line_top."""

    def __init__(self, path):
        self.net = cv2.dnn.readNetFromONNX(path)
        with open(side_file(path)) as f:
            side = json.load(f)
        self.mult = int(side['mult'])
        self.shape = side.get('shape')  # 모델 입력 격자 (행, 열), 없으면 배수로 채움
        self.cut = math.log(side['thr'] / (1.0 - side['thr']))  # 확률 기준값 -> 점수

    def __call__(self, rgb, occ, cam, lp, xp=None):
        """Return the uint8 top-view mask (255 = line cell) of one RGB image; occ =
        pixels covered by neighbor cars (xp is unused: same call as line_top).
        """
        gray, seen, cars = top_gray(cam.rectify(rgb), occ, cam, lp)
        hidden = cars | ~seen
        h, w = gray.shape
        if self.shape:  # 격자가 모델보다 크면 먼 쪽을 잘라 안 보임으로 (시뮬 카메라)
            gray, hidden = fit(gray, self.shape, 0), fit(hidden, self.shape, True)
        self.net.setInput(to_input(gray, hidden, self.mult)[None])
        score = fit(np.squeeze(self.net.forward()), (h, w), -np.inf)
        return ((score >= self.cut) & ~fit(hidden, (h, w), True)).astype(np.uint8) * 255
