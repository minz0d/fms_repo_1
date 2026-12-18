"""src/pinky_wall_parking_maneuver/test/test_slot_parallel_follow.py

slot_parallel 정렬·추종·칸 선 시험

역할: 마무리 정렬이 허용 범위로 돌아오는지, 단륜차 모델로 따라가 칸 안에서 끝나는지, 칸 선 침범 깊이, 230 칸 전진 진입이 칸 선을 넘지 않는지,
      이웃 상자. (test_slot_parallel.py 에서 나눔, 파일 200 줄 규칙)
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import math  # 각도 계산

# --- 외부 라이브러리 ---------------------------------------------------------------
import numpy as np  # 점 배열

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.car_path import PathFollower  # 경로 추종
from pinky_wall_parking_maneuver.obstacles import (
    ObsParams,  # 장애물 파라미터
    Obstacles,  # 장애물 묶음
    pose_collides,  # 자세 충돌
)
from pinky_wall_parking_maneuver.slot_lines import (
    line_boxes,  # 이웃 칸 상자
    line_intrusion,  # 칸 선 침범 깊이
)
from pinky_wall_parking_maneuver.slot_neighbors import neighbor_boxes  # 이웃 핑키 상자
from pinky_wall_parking_maneuver.slot_parallel import (
    Slot,  # 칸
    SlotParams,  # 칸 파라미터
    plan_align,  # 마무리 정렬
    plan_slot_parallel,  # 전체 경로
)
from slot_parallel_helpers import CAR, HL, OP, curb_gap, scene


def test_align_returns_to_tolerance():
    sp, slot = SlotParams(), Slot(0.3, -0.1, math.radians(20), 1)  # 회전한 칸
    nbs, obs = scene(slot, 0.170, sp)
    for err in ((0.003, 0.002, -8.0), (-0.010, 0.004, 5.0), (0.0, -0.003, -3.0)):
        pose = slot.to_world(
            (0.017 + err[0], err[1], math.radians(err[2]))
        )  # 칸 안 어긋난 자세
        gears = plan_align(pose, slot, nbs, CAR, OP, sp)
        x, y, a = slot.to_slot(gears[-1][0][-1])  # 끝 (칸 좌표)
        assert (
            abs(a) <= sp.tol_yaw + 1e-9
            and abs(y) <= sp.tol_y
            and abs(x - 0.017) <= sp.tol_x
        )
        assert all(
            np.hypot(*np.diff(p[:, :2], axis=0).T).sum() >= sp.align_min - 1e-3
            for p, _ in gears
        )
        near = Obstacles(boxes=obs.boxes[:2])  # 이웃만 (연석은 선으로 검사)
        assert not any(
            pose_collides(tuple(q), near, ObsParams(margin=0.0))
            for p, _ in gears
            for q in p
        )
        low = min(0.0, curb_gap(slot, sp, pose)) - 1e-6  # 정렬은 연석 선까지
        assert all(curb_gap(slot, sp, q) >= low for p, _ in gears for q in p)
    assert plan_align(slot.to_world((0.017, 0.0, 0.0)), slot, nbs, CAR, OP, sp) == []


def test_follow_ends_in_slot():
    sp, slot = SlotParams(entry_gear=1), Slot(0.0, 0.0, 0.0, 1)  # 전진 진입 (빠른 경우)
    nbs, _ = scene(slot, 0.170, sp)
    gears = plan_slot_parallel(
        (-0.6, 0.2, 0.0), slot, nbs, (-0.9, 0.9, -0.07, 0.5), CAR, OP, sp
    )
    # 추종기, 단륜차 자세
    follow = PathFollower(gears, CAR)
    (x, y, th) = (-0.6, 0.2, 0.0)
    bodies = Obstacles(boxes=nbs)  # 이웃 차체 (여유 없음)
    for _ in range(8000):
        if follow.done:
            break
        v, w = follow.step((x, y, th))
        x, y, th = (
            x + v * 0.05 * math.cos(th),
            y + v * 0.05 * math.sin(th),
            th + w * 0.05,
        )
        assert abs(w) <= abs(v) / CAR.turn_radius + 1e-9  # 제자리 회전 없음
        assert not pose_collides(
            (x, y, th), bodies, ObsParams(margin=0.0)
        )  # 실제 접촉 없음
    assert follow.done
    fix = plan_align((x, y, th), slot, nbs, CAR, OP, sp)  # 마무리 정렬
    for pts, _ in fix or []:
        x, y, th = pts[-1]  # 정렬 끝 (이상 추종)
    assert (
        math.hypot(x + (OP.body_x[0] + OP.body_x[1]) / 2, y) < 0.016
        and abs(math.degrees(th)) <= 1.0
    )


def test_line_intrusion_depth():
    # 회전한 230 칸
    sp = SlotParams(length=0.230)
    slot = Slot(0.3, -0.1, math.radians(20), 1)
    off = (OP.body_x[0] + OP.body_x[1]) / 2  # 차체 중심 (base 기준)
    assert (
        line_intrusion(slot.to_world((-off, 0.0, 0.0)), slot, sp, OP) == 0.0
    )  # 칸 가운데
    pose = slot.to_world((0.115 - off, 0.0, 0.0))  # 차체 중심 = 나눔 선
    assert abs(line_intrusion(pose, slot, sp, OP) - HL) < 1e-9
    assert line_intrusion(slot.to_world((0.115 - off, 0.2, 0.0)), slot, sp, OP) == 0.0


def test_keep_lines_230_forward():
    slot = Slot(0.0, 0.0, 0.0, 1)
    start = (-0.6, 0.2, 0.0)
    bounds = (-0.9, 0.9, -0.07, 0.5)
    for keep, style in ((True, 'multi'), (False, 'video')):
        sp = SlotParams(length=0.230, entry_gear=1, style=style, keep_lines=keep)
        nbs, obs = scene(slot, 0.230, sp)
        gears = plan_slot_parallel(start, slot, nbs, bounds, CAR, OP, sp)
        assert gears is not None
        assert not any(
            pose_collides(tuple(q), obs, ObsParams(margin=0.0))
            for p, _ in gears
            for q in p
        )
        depth = max(
            line_intrusion(q, slot, sp, OP) for p, _ in gears for q in p
        )  # 최대 침범 깊이
        assert depth < 1e-6 if keep else depth > 0.03  # 넘지 않음 / S 자는 넘음


def test_neighbor_boxes_front_only():
    slot = Slot(0.6, -0.2, math.radians(10.0), 1)
    sp = SlotParams(length=0.230)
    front = [
        slot.to_world((0.230 + d, 0.0, 0.0))[:2] for d in (0.0, 0.01)
    ]  # 앞 칸에 물체 격자 2 개
    boxes, notes = neighbor_boxes(front + [(0.0, 0.0)], slot, sp)  # 먼 격자는 안 봄
    assert len(boxes) == 1 and math.isclose(boxes[0].yaw, slot.yaw)
    assert 'empty' in notes[0] and 'occupied (2 cells)' in notes[1]
    rear, front = line_boxes(
        slot, SlotParams(length=0.230, keep_lines=True, line_margin=0.004)
    )  # 칸 선 여유 4 mm
    edges = [
        slot.to_slot((b.cx, b.cy, 0.0))[0] + k * b.hl
        for b, k in ((rear, 1), (front, -1))
    ]  # 칸 쪽 끝
    assert all(
        math.isclose(e, v, abs_tol=1e-9)
        for e, v in zip(edges, (-0.111, 0.111), strict=False)
    )
