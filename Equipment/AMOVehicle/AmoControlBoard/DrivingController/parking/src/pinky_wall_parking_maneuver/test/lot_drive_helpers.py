"""src/pinky_wall_parking_maneuver/test/lot_drive_helpers.py - 주차장 주행 시험 도우미

역할: lot_drive 시험들 (test_lot_drive, test_lot_route) 이 같이 쓰는 지도 경로, odom 원점, 단륜차 주행 (run).
      (파일 200 줄 규칙으로 나눔)
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import math  # 각도
from pathlib import Path  # 지도 파일

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.pose_math import (
    compose,  # 자세 곱
    relative,  # 상대 자세
)
from pinky_wall_parking_maneuver.search_params import DEFAULTS  # 확정 허용 오차

# --- 외부 라이브러리 ---------------------------------------------------------------
from pinky_wall_parking_vision.arrow_find import ArrowEye  # 카메라 믿을 거리

MAP = (
    Path(__file__).resolve().parents[2]
    / 'pinky_wall_parking_sim'
    / 'config'
    / 'lot_v28_map.yaml'
)
ODOM0, DT = (3.0, -2.0, 0.7), 0.05  # 지도와 다른 odom 원점, 주기
CAM = Path(__file__).resolve().parents[2] / 'pinky_wall_parking_vision/config'
LEAD = ArrowEye(
    str(CAM / 'camera_pinky1.yaml'), DEFAULTS['confirm_tol']
).far  # 실물 lead_min (lot_real_args)


def asked(d):
    """Return True once d told its search node the row ended (run's until)."""
    return d.asked


def run(d, odom, real, states, t=0.0, t_max=120.0, until=None):
    """Drive d on a unicycle (no error) while its state is in states.

    odom = odom pose now, real = true map pose of odom ODOM0 (where the robot was
    placed), until(d) = stop early (None = never). Return (true map poses, commands,
    odom at the end).
    """
    poses, cmds, t_end = [], [], t + t_max
    while d.state in states and t < t_end and not (until and until(d)):
        v, w = d.step(odom, t)
        cmds.append((v, w))
        x, y, a = odom
        odom = (x + v * DT * math.cos(a), y + v * DT * math.sin(a), a + w * DT)
        poses.append(compose(real, relative(ODOM0, odom)))
        t += DT
    d.step(odom, t)
    return poses, cmds, odom
