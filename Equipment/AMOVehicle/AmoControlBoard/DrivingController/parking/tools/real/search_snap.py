"""tools/real/search_snap.py - 탐색 한 장의 장면 그림 (search_eval --snap)

역할: 영상 한 장을 처리한 뒤의 상태를 그림 한 장으로 저장해, 무엇을 선으로 보고 무엇을 가렸는지 눈으로 확인한다.
      왼쪽 = 카메라 영상 (라이다로 가린 영역 빨강), 오른쪽 = 로봇 둘레 지도: 선으로 판정된 지도 칸 흰색, 라이다 물체 칸 주황,
      맞춘 선 노랑 (LaneRef 가 뺀 선 보라), 고른 차선 초록, 칸 후보 하늘색 (첫째 굵게), 로봇 차체 분홍.
실행: 라이브러리 (search_eval 에서 호출).
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import math  # 각도

# --- 외부 라이브러리 ---------------------------------------------------------------
import cv2  # 그리기
import numpy as np  # 배열

# --- 패키지 ---------------------------------------------------------------------------
from pinky_wall_parking_maneuver.lane_frame import frame  # 차선 고르기
from pinky_wall_parking_maneuver.obstacles import body_half  # 차체 치수
from pinky_wall_parking_vision.line_slot import occluder_mask  # 라이다 가림 영역


def snap_image(path, bgr, boxes, lmap, raw, lines, occ_pts, cands, odom, fp, op, text):
    """Save one picture: camera image (lidar-hidden area in red) beside the line map
    around the robot.
    """
    # 지도 그림: px/m, 로봇 기준 범위
    cam = lmap.cam
    lp = lmap.lp
    scale = 800.0
    span = (-0.15, 0.75, -0.45, 0.45)
    left = cam.rectify(bgr).copy()
    hid = occluder_mask(boxes, cam, lp) > 0
    left[hid] = (0.45 * left[hid] + 0.55 * np.array([0, 0, 255])).astype(
        np.uint8
    )  # 라이다로 가린 영역 = 빨강
    h = int((span[3] - span[2]) * scale)
    right = np.zeros((h, int((span[1] - span[0]) * scale), 3), np.uint8)

    def px(p):  # 지도 점 -> 그림 (x 오른쪽, y 위)
        return (
            int(round((p[0] - odom[0] - span[0]) * scale)),
            int(round(h - (p[1] - odom[1] - span[2]) * scale)),
        )

    ys, xs = np.nonzero(lmap.evidence())
    x0, _, y0, _ = lmap.mp.bounds
    for q in np.column_stack(
        [x0 + xs * lp.res, y0 + ys * lp.res]
    ):  # 선으로 판정된 지도 칸 = 흰색
        cv2.circle(right, px(q), 1, (255, 255, 255), -1)
    for q in occ_pts:  # 라이다 물체 칸 = 주황
        cv2.circle(right, px(q), 4, (0, 140, 255), -1)

    def seg(ln, color, thick):
        th, d, s0, s1 = ln
        m = np.array([-math.sin(th), math.cos(th)])
        u = np.array([math.cos(th), math.sin(th)])
        cv2.line(
            right, px(m * d + u * s0), px(m * d + u * s1), color, thick, cv2.LINE_AA
        )

    kept = {tuple(ln) for ln in lines}
    for ln in raw:  # 맞춘 선: 쓴 것 노랑, 뺀 것 보라
        seg(ln, (0, 220, 255) if tuple(ln) in kept else (255, 0, 200), 1)
    fr = frame(lines, odom, fp)
    if fr is not None:  # 차선으로 고른 선 = 초록
        e, n, t0, (s0, s1) = fr
        cv2.line(
            right, px(n * t0 + e * s0), px(n * t0 + e * s1), (0, 255, 0), 2, cv2.LINE_AA
        )
    for i, c in enumerate(cands):  # 칸 후보 = 하늘색 (첫째 굵게)
        e = np.array([math.cos(c.yaw), math.sin(c.yaw)])
        n = np.array([-math.sin(c.yaw), math.cos(c.yaw)])
        box = [
            np.array([c.cx, c.cy]) + a * e * c.length / 2 + b * n * c.width / 2
            for a, b in ((1, 1), (1, -1), (-1, -1), (-1, 1))
        ]
        cv2.polylines(
            right,
            [np.array([px(q) for q in box], np.int32)],
            True,
            (255, 220, 0),
            2 if i == 0 else 1,
        )
    hl, hw, off = body_half(op)
    e = np.array([math.cos(odom[2]), math.sin(odom[2])])
    n = np.array([-math.sin(odom[2]), math.cos(odom[2])])
    body = [
        np.array(odom[:2]) + e * (off + a * hl) + n * b * hw
        for a, b in ((1, 1), (1, -1), (-1, -1), (-1, 1))
    ]
    cv2.polylines(
        right, [np.array([px(q) for q in body], np.int32)], True, (200, 100, 255), 2
    )  # 로봇 차체
    left = cv2.resize(left, (int(left.shape[1] * h / left.shape[0]), h))
    out = np.hstack([left, right])
    cv2.putText(
        out,
        text,
        (8, 22),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.6,
        (255, 255, 255),
        2,
        cv2.LINE_AA,
    )
    cv2.imwrite(path, out)
