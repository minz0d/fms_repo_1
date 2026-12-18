"""src/pinky_wall_parking_maneuver/test/slot_parallel_helpers.py - 평행 칸 시험 도우미

역할: slot_parallel 시험들이 같이 쓰는 기본 파라미터, 이웃·연석 장면 (scene), 연석 간격 (curb_gap), 경로 점 검사
      (check_inside). (test_slot_parallel.py 에서 나눔, 파일 200 줄 규칙)
"""

# --- 외부 라이브러리 ---------------------------------------------------------------
import numpy as np  # 점 배열

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.car_path import CarParams  # 차량 파라미터
from pinky_wall_parking_maneuver.obstacles import (
    Obb,  # 상자
    ObsParams,  # 장애물 파라미터
    Obstacles,  # 장애물 묶음
    pose_collides,  # 자세 충돌
    robot_obb,  # 내 차체
)

CAR = CarParams()  # 기본 차량 파라미터


OP = ObsParams()  # 기본 장애물 파라미터


HL = 0.059  # 핑키 반길이


HW = 0.055  # 핑키 반폭


def scene(slot, length, sp):
    """Return (neighbors centered in their slots, Obstacles with margin and curb) for a
    slot.
    """
    nbs = []  # 이웃 (world)
    for sx in (-length, length):
        x, y, a = slot.to_world((sx, 0.0, 0.0))  # 이웃 칸 중심
        nbs.append(Obb(x, y, a, HL, HW))
    cx, cy, _ = slot.to_world(
        (0.0, -sp.width / 2 + sp.curb_margin - 0.5, 0.0)
    )  # 연석 상자 (선 안쪽 여유)
    boxes = [Obb(b.cx, b.cy, b.yaw, HL + sp.margin, HW + sp.margin) for b in nbs]
    return nbs, Obstacles(boxes=boxes + [Obb(cx, cy, slot.yaw, 2.0, 0.5)])


def curb_gap(slot, sp, pose):
    """Return the distance (m) from the body's lowest corner to the curb line (slot
    frame, + = inside).
    """
    return (
        min(slot.to_slot((x, y, 0.0))[1] for x, y in robot_obb(pose, OP).corners())
        + sp.width / 2
    )


def check_inside(moves, slot, obs, sp):
    """Assert collision free, |k| <= 1/R, |slot yaw| <= max_yaw, alternating gears,
    parked at the end.
    """
    op = ObsParams(margin=0.0)  # 여유는 상자에 포함
    for (pts, d), nxt in zip(moves, moves[1:] + [None], strict=False):
        p = np.array(pts)  # 자세 배열
        assert not any(pose_collides(tuple(q), obs, op) for q in pts)
        assert all(abs(slot.to_slot(q)[2]) <= sp.max_yaw + 1e-6 for q in pts)
        assert all(
            curb_gap(slot, sp, q) >= sp.curb_margin - 1e-6 for q in pts
        )  # 연석 선 안쪽 (따로 검사)
        ds = np.hypot(*np.diff(p[:, :2], axis=0).T)  # 점 간격
        dyaw = np.abs(np.arctan2(np.sin(np.diff(p[:, 2])), np.cos(np.diff(p[:, 2]))))
        assert np.all(dyaw <= ds / sp.radius * 1.01 + 1e-6)  # 제자리 회전 없음
        assert nxt is None or nxt[1] == -d or sp.style == 'video'  # multi: 기어 번갈아
    x, y, a = slot.to_slot(moves[-1][0][-1])  # 마지막 자세 (칸 좌표)
    assert (
        abs(x + OP.body_x[0] / 2 + OP.body_x[1] / 2) < 1e-6
        and abs(y) < 1e-6
        and abs(a) < 1e-6
    )
