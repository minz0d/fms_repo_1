"""src/pinky_wall_parking_vision/test/test_occluders.py

높이 있는 가림 상자 시험 (세워 둔 물체 뒤를 선에서 빼기)

역할: line_slot.occluder_mask 가 상자의 높이 (6 번째 값) 를 쓰는지, 그 가림으로 실물 영상의 가짜 선이 사라지는지 확인한다.
      - 0.6 m 앞 격자: 높이를 준 상자 (1 m) 는 그 자리 바닥부터 화면 맨 위 줄까지 가리고, 높이 없는 상자
        (이웃 차 0.15 m) 는 맨 위까지 가지 않음
      - 실물 영상 (1호기, 12-03 검은 판 + 흰 선 10 mm, 3 번 칸에 종이블럭 2 단): 가림 없이는 블럭 옆면 무늬가 바닥으로
        늘어져 진행 방향에서 10~40 deg 비스듬한 긴 선 (0.1 m 이상) 이 생김. 라이다가 본 자리
        (data/r1_block_w10_boxes.txt, 로봇 기준 1 cm 격자) 를 높이 1 m 상자로 주면 그런 선이 없고, 차선 쪽 선 (3
        deg 안, 0.3 m 이상) 은 남음
실행: cd ~/pinky_wall_parking && python3 -m pytest -q
        src/pinky_wall_parking_vision/test/test_occluders.py
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import math  # 각도
from pathlib import Path  # 시험 자료 경로

# --- 외부 라이브러리 ---------------------------------------------------------------
import cv2  # 영상 읽기
import numpy as np  # 배열

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_vision.line_extract import line_top  # 선 마스크
from pinky_wall_parking_vision.line_fit import fit_lines  # 직선 맞춤
from pinky_wall_parking_vision.line_map import LineMap  # 카메라·파라미터 묶음
from pinky_wall_parking_vision.line_slot import occluder_mask  # 시험 대상

ROOT = Path(__file__).resolve().parents[1]
DATA = ROOT / 'test' / 'data'
MAP = LineMap.with_camera(
    str(DATA / 'camera_pinky1_2026-11-30.yaml')
)  # 1호기 카메라 (기준을 잡은 때의 값)
HALF, TALL = 0.005, 1.0  # 격자 반크기, 모르는 높이 (m)


def lines(rgb, boxes):
    """Return [(angle from the heading in deg, length m)] of the lines found in one
    image.
    """
    top = line_top(rgb, occluder_mask(boxes, MAP.cam, MAP.lp), MAP.cam, MAP.lp, MAP.xp)
    return [
        (abs(math.degrees(math.remainder(th, math.pi))), s1 - s0)
        for th, _, s0, s1 in fit_lines(top, MAP.lp)
    ]


def test_tall_box_hides_up_to_the_image_top():
    spot = (0.60, -0.10, 0.0, HALF, HALF)  # 0.6 m 앞 바닥의 한 격자
    low = occluder_mask([spot], MAP.cam, MAP.lp)
    tall = occluder_mask([spot + (TALL,)], MAP.cam, MAP.lp)
    u, v = (
        int(round(p)) for p in MAP.cam.pixel(np.array([spot[:2]]))[0][0]
    )  # 그 격자의 픽셀
    assert (
        tall[0, u] and tall[v - 2, u] and not tall[v + 12, u]
    )  # 바닥 지점부터 맨 위 줄까지
    assert not low[0, u] and low[v - 2, u]  # 높이 없음 (0.15 m): 맨 위까지는 아님


def test_lidar_spots_remove_block_streaks():
    rgb = cv2.cvtColor(cv2.imread(str(DATA / 'r1_block_w10.jpg')), cv2.COLOR_BGR2RGB)
    spots = np.loadtxt(DATA / 'r1_block_w10_boxes.txt')
    boxes = [(x, y, yaw, HALF, HALF, TALL) for x, y, yaw in spots]

    def streaks(found, min_len):
        return [f for f in found if 10.0 < f[0] < 40.0 and f[1] >= min_len]

    assert len(streaks(lines(rgb, []), 0.10)) >= 3  # 가림 없음: 가짜 선 여러 개
    found = lines(rgb, boxes)
    assert not streaks(found, 0.05)  # 가림 있음: 없음
    assert any(a < 3.0 and n > 0.30 for a, n in found)  # 차선 쪽 선은 그대로
