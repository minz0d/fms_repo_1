"""src/pinky_wall_parking_maneuver/test/test_slot_search.py - 칸 안 움직임 배열 계산 시험

역할: 한 노드의 움직임을 배열로 한 번에 계산하는 InSlot.strokes / hits 가, 자세를 하나씩 계산·검사하는 방식
      (아래 ref_stroke, InSlot.hit = 스칼라 SAT) 과 같은 점, 같은 끝, 같은 "처음 빠져나온 점" 을 내는지 확인한다.
      장면: 실물 240 mm 칸 (keep_lines, 이웃 없음), 230 mm 칸 (앞뒤 이웃 차, 한 대는 3 deg 틀어짐, 칸이 오른쪽).
      주차 경로 (style multi) 의 마지막 움직임은 직진: 돌면서 끝나면 정지 위치 오차가 그대로 방향 오차가 됨.
      장면 wall: 찬 칸 하나 + 차로를 가로지른 벽 (1 cm 격자 상자 70 개, 12-09 실물). hits 는 검사할 자세들에서 먼 상자를
      먼저 빼는데, 자세 묶음이 칸 안 / 차로 / 벽 앞 / 벽 위 어디에 있든 스칼라 SAT (상자 전부 검사) 와 같아야 함.
실행: cd ~/pinky_wall_parking/src/pinky_wall_parking_maneuver && python3 -m pytest -q
        test/test_slot_search.py
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import math  # 각도

# --- 외부 라이브러리 ---------------------------------------------------------------
import numpy as np  # 자세 배열
import pytest  # 장면별 시험

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.obstacles import (
    Obb,  # 이웃 차 상자
    ObsParams,  # 차체 치수
)
from pinky_wall_parking_maneuver.slot_parallel import (
    Slot,  # 칸
    SlotParams,  # 칸 파라미터
)
from pinky_wall_parking_maneuver.slot_search import InSlot  # 칸 안 탐색

OP = ObsParams()
HL = (OP.body_x[1] - OP.body_x[0]) / 2  # 차체 반길이


def scene(name):
    if name == 'real240':  # 12-01 실물 칸 (탐색이 잰 크기)
        slot = Slot(0.375, -0.164, math.radians(0.4), 1)
        return InSlot(
            slot,
            [],
            OP,
            SlotParams(length=0.240, width=0.132, entry_gear=1, keep_lines=True),
        )
    if name == 'wall':  # 찬 칸 + 벽 격자 (칸 중심 앞 0.33 m)
        slot = Slot(5.605, -0.772, math.radians(-1.3), 1)
        nbs = [Obb(*slot.to_world((-0.230, 0.0, 0.0)), 0.115, 0.067)]
        nbs += [
            Obb(*slot.to_world((0.33, -0.30 + 0.01 * i, 0.0)), 0.005, 0.005)
            for i in range(70)
        ]
        return InSlot(
            slot,
            nbs,
            OP,
            SlotParams(length=0.230, width=0.134, entry_gear=1, keep_lines=True),
        )
    slot = Slot(0.360, -0.330, math.radians(20.0), -1)  # 이웃 차 사이 230 mm 칸
    nbs = [
        Obb(*slot.to_world((-0.230, 0.0, 0.0)), HL, OP.body_w),
        Obb(*slot.to_world((0.230, 0.002, math.radians(3.0))), HL, OP.body_w),
    ]
    return InSlot(slot, nbs, OP, SlotParams(length=0.230, entry_gear=-1))


def ref_out(ins, p):
    r = ins.body(p)  # 차체 전체가 차선 쪽 선 + 여유 위
    return r[1] - r[4] * abs(r[3]) - r[5] * abs(r[2]) > ins.top


def ref_stroke(ins, p, d, k):
    out, (x, y, th), ds = [], p, ins.sp.ds  # 자세를 하나씩 (배열 계산 전 방식)
    while len(out) * ds < ins.sp.reach:
        t2 = th + d * k * ds
        if k == 0:
            nx, ny = x + d * ds * math.cos(th), y + d * ds * math.sin(th)
        else:
            nx = x + (math.sin(t2) - math.sin(th)) / k
            ny = y - (math.cos(t2) - math.cos(th)) / k
        if ins.hit((nx, ny, t2)):
            break
        x, y, th = nx, ny, t2
        out.append((x, y, th))
    return out, next((i for i, z in enumerate(out) if ref_out(ins, z)), None)


@pytest.mark.parametrize('name', ['real240', 'nbs230'])
def test_strokes_match_one_by_one(name):
    ins = scene(name)
    moves = ins.park()
    assert moves is not None
    k, starts = 1.0 / ins.sp.radius, [ins.goal]  # 출발: 주차 자세 + 경로 위 자세
    starts += [ins.slot.to_slot(pts[len(pts) // 2]) for pts, _ in moves]
    total = 0
    for p in starts:
        for d in (1, -1):
            ks = (k, -k, 0.0)
            for kk, (pts, fo) in zip(ks, ins.strokes(p, d, ks), strict=False):
                ref, ref_fo = ref_stroke(ins, p, d, kk)
                assert len(pts) == len(ref) and fo == ref_fo
                assert np.allclose(
                    np.array(pts).reshape(-1, 3),
                    np.array(ref).reshape(-1, 3),
                    rtol=0.0,
                    atol=1e-12,
                )
                total += len(pts)
    assert total > 1000  # 빈 비교가 아님


@pytest.mark.parametrize('name', ['real240', 'nbs230'])
def test_hits_match_scalar_sat(name):
    ins, rng = scene(name), np.random.default_rng(0)
    # 칸 둘레 자세
    x = rng.uniform(-0.25, 0.25, 3000)
    y = rng.uniform(-0.08, 0.20, 3000)
    th = rng.uniform(-0.9, 0.9, 3000)  # 각도 한도 (45 deg) 밖 포함
    c, s = np.cos(th), np.sin(th)
    got = ins.hits(x + ins.off * c, y + ins.off * s, c, s, th)
    ref = [ins.hit(p) for p in zip(x.tolist(), y.tolist(), th.tolist(), strict=False)]
    assert (
        got.tolist() == ref and 300 < sum(ref) < 2700
    )  # 닿는 / 안 닿는 자세가 모두 있음


@pytest.mark.parametrize(
    'center, spread',
    [
        ((0.0, 0.05), 0.03),
        ((0.05, 0.20), 0.10),
        ((0.25, 0.20), 0.05),
        ((0.30, 0.16), 0.04),
        ((0.10, 0.10), 0.40),
    ],
)
def test_hits_match_scalar_sat_with_many_far_boxes(center, spread):
    ins, rng = scene('wall'), np.random.default_rng(1)
    x, y = (
        rng.uniform(v - spread, v + spread, 800) for v in center
    )  # 한 묶음 = 한 곳에 모인 자세들
    th = rng.uniform(-0.9, 0.9, 800)
    c, s = np.cos(th), np.sin(th)
    got = ins.hits(x + ins.off * c, y + ins.off * s, c, s, th)
    ref = [ins.hit(p) for p in zip(x.tolist(), y.tolist(), th.tolist(), strict=False)]
    assert got.tolist() == ref and 0 < sum(ref) < 800  # 닿는 / 안 닿는 자세가 모두 있음


def test_wall_scene_parks_and_wall_cells_can_be_hit():
    ins = scene('wall')
    assert (
        ins.park() is not None and len(ins.boxes) > 70
    )  # 상자 70 개 넘는 장면에서 경로
    assert ins.hit((0.30, 0.20, 0.0)) and not ins.hit(
        (0.10, 0.20, 0.0)
    )  # 벽 앞 = 닿음, 차로 = 안 닿음


@pytest.mark.parametrize('name', ['real240', 'nbs230'])
def test_park_ends_with_a_straight_move(name):
    ins = scene(name)
    moves = ins.park()
    last = np.array(
        [ins.slot.to_slot(p) for p in moves[-1][0]]
    )  # 마지막 움직임 (칸 좌표)
    assert len(last) >= 5 and np.allclose(
        last[:, 2], 0.0, atol=1e-9
    )  # 방향 0 그대로 (직진)
    assert np.allclose(last[:, 1], 0.0, atol=1e-9) and np.allclose(
        last[-1], ins.goal, atol=1e-9
    )
    assert any(
        abs(q[2] - p[2]) > 1e-6
        for pts, _ in moves[:-1]
        for p, q in zip(pts, pts[1:], strict=False)
    )  # 그 앞은 조향 있음
