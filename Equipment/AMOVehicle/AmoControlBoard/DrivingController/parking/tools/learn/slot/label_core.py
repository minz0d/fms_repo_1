"""tools/learn/slot/label_core.py - 실물 영상의 선 정답: 룰이 모아 맞춘 선을 각 영상 격자에 다시 그림

역할: 한 주행에서 룰이 여러 장을 쌓아 맞춘 선 (LineMap.lines) 중 확정 칸의 줄에 붙은 것 (차선 쪽 선, 연석 쪽 선,
      나눔 선) 만 골라 (structure) 그 둘레를 지도 격자에 표시하고 (class_map), 영상마다 그 장의 자세로 바닥
      격자에 옮겨 정답을 만든다 (frame_label). 손 표시 없음.
정답: 1 = 선 (줄의 선 둘레 안에서 그 영상의 룰이 선이라 한 칸: 자세 오차가 있어도 영상의 선 위에 놓임),
      0 = 선 아님, ignore = 정답 없음. 정답 없음 = 가려짐·화면 밖·지도 밖, 줄의 선 둘레인데 룰이 선이라 하지
      않은 칸, "모르는 곳" (줄 앞뒤 밖, 연석 바깥 curb_out 너머) 에서 룰이 선이라 한 칸. 차로 쪽, 줄의
      칸들 안 (이웃 칸 포함, 라이다가 가린 곳은 정답 없음), 연석 바깥 curb_out 안은 선이 없는 것이 확실한
      곳이라 룰이 선이라 해도 0 (반사, 물체의 흰 줄 같은 가짜 선을 배우는 자리).
좌표: 지도 = 탐색 출발 기준 (LineMap). 칸 좌표 = 칸 중심 원점, u = 칸 방향, v = 왼쪽.
실행: 라이브러리 (label_real.py, test_label_core.py)
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import math  # 각도

# --- 외부 라이브러리 ---------------------------------------------------------------
import cv2  # 격자 변환
import numpy as np  # 배열
from pinky_wall_parking_vision.line_extract import line_top  # 룰 선 칸
from pinky_wall_parking_vision.line_slot import occluder_mask  # 이웃 차 영역
from pinky_wall_parking_vision.map_math import grid_affine  # 로봇 격자 -> 지도 격자
from pinky_wall_parking_vision.top_input import top_gray  # 바닥 그림

UNKNOWN, NEAR, CLEAR = (
    0,
    1,
    2,
)  # 지도 칸: 모르는 곳, 줄의 선 둘레, 선이 없는 것이 확실한 곳


def to_slot(slot, x, y):
    """Return (u, v) of map points in the slot frame (slot = (cx, cy, yaw))."""
    c, s = math.cos(slot[2]), math.sin(slot[2])
    dx, dy = x - slot[0], y - slot[1]
    return c * dx + s * dy, -s * dx + c * dy


def ends(line):
    """Return the two map-frame end points of a line (theta, d, s0, s1)."""
    th, d, s0, s1 = line
    e, n = (
        np.array([math.cos(th), math.sin(th)]),
        np.array([-math.sin(th), math.cos(th)]),
    )
    return e * s0 + n * d, e * s1 + n * d


def structure(lines, slot, size, cfg):
    """Return the map lines that belong to the row of the confirmed slot: parallel
    lines on a slot side edge, perpendicular lines between the two side edges.
    """
    half, tol, keep = size[1] / 2, cfg['match_tol'], []
    for ln in lines:
        (u0, v0), (u1, v1) = (to_slot(slot, *p) for p in ends(ln))
        turn = abs(math.degrees(math.atan2(v1 - v0, u1 - u0)))
        if min(turn, 180.0 - turn) <= cfg['angle_tol']:  # 나란: 차선 쪽 / 연석 쪽 선
            if abs(abs((v0 + v1) / 2) - half) <= tol:
                keep.append(ln)
        elif abs(turn - 90.0) <= cfg['angle_tol']:  # 수직: 나눔 선
            if max(abs(v0), abs(v1)) <= half + tol:
                keep.append(ln)
    return keep


def class_map(lm, lines, slot, size, cfg):
    """Return the uint8 map-grid image of cell classes (UNKNOWN, NEAR, CLEAR) for the
    kept lines and the confirmed slot (lm = LineMap of the run).
    """
    res, (x0, _, y0, _) = lm.lp.res, lm.mp.bounds
    gx, gy = np.meshgrid(np.arange(lm.size[0]), np.arange(lm.size[1]))
    u, v = to_slot(slot, x0 + gx * res, y0 + gy * res)
    edge = cfg['line_w'] / 2 + cfg['band']  # 선 가운데에서 띠 바깥까지
    lane = np.sign(to_slot(slot, 0.0, 0.0)[1])  # 출발 자리 (차로) 가 있는 쪽
    us = [to_slot(slot, *p)[0] for ln in lines for p in ends(ln)] or [0.0]
    u0 = min(min(us), -size[0] / 2) + edge  # 줄의 앞뒤 끝 (맞춘 선이 닿은 곳까지)
    u1 = max(max(us), size[0] / 2) - edge
    row = (u > u0) & (u < u1) & (np.abs(v) < size[1] / 2 - edge)  # 줄의 칸들 안
    side = lane * v - size[1] / 2 - edge  # 차선 쪽 선 / 연석 쪽 선 바깥 거리
    curb = (-lane * v - size[1] / 2 - edge > 0) & (
        -lane * v - size[1] / 2 - edge < cfg['curb_out']
    )
    out = np.where(row | (side > 0) | curb, CLEAR, UNKNOWN).astype(np.uint8)
    x, y = x0 + gx * res, y0 + gy * res
    near = np.full(out.shape, np.inf)  # 가장 가까운 선까지 거리 (m)
    for ln in lines:
        (ax, ay), (bx, by) = ends(ln)
        n = math.hypot(bx - ax, by - ay)
        t = np.clip(((x - ax) * (bx - ax) + (y - ay) * (by - ay)) / n, 0.0, n) / n
        near = np.minimum(
            near, np.hypot(x - ax - t * (bx - ax), y - ay - t * (by - ay))
        )
    out[near <= edge] = NEAR
    return out


def frame_input(lm, rgb, boxes):
    """Return (gray top view, hidden cells, rule line cells) of one image, computed
    like the search (boxes = neighbor boxes of that image, robot frame).
    """
    occ = occluder_mask(boxes or [], lm.cam, lm.lp)
    gray, seen, cars = top_gray(lm.cam.rectify(rgb), occ, lm.cam, lm.lp)
    return gray, cars | ~seen, line_top(rgb, occ, lm.cam, lm.lp, lm.xp) > 0


def frame_label(lm, classes, pose, hidden, rule, ignore):
    """Return the uint8 label of one image taken at map pose: classes moved onto the
    robot ground grid, then the ignore rules of the module docstring.
    """
    m = grid_affine(pose, lm.lp, lm.mp.bounds)
    c = cv2.warpAffine(
        classes,
        m,
        hidden.shape[::-1],
        flags=cv2.INTER_NEAREST | cv2.WARP_INVERSE_MAP,
        borderValue=ignore,
    )
    label = ((c == NEAR) & rule).astype(np.uint8)  # 줄의 선 둘레에서 룰이 본 선 칸
    unsure = ((c == NEAR) & ~rule) | ((c == UNKNOWN) & rule)
    label[(c == ignore) | unsure | hidden] = ignore
    return label
