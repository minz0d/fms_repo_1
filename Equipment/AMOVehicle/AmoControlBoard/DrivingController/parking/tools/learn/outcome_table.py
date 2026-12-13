"""tools/learn/outcome_table.py - 확정 칸 오차별 주차 결과 표 (경로 계산 그대로, ROS 없음)

역할: 빠른 환경의 주차 결과 (cand_outcome) 를 실제 계획으로 정하는 표. 장면 (뒤·앞 이웃 칸 =
      찬 칸 / 빈 칸 / 줄 끝) x 기어 (전진 / 후진) x 확정 칸 오차 (앞뒤 ea, 옆 ec) 마다 주차 노드와
      같은 계산 (neighbor_boxes -> plan_inside -> plan_slot_parallel) 을 "잰 칸" 으로 돌리고,
      나온 경로를 "참 칸" 으로 잰다: 계획 실패, 경로 중 칸 선 침범 최대 (line_intrusion, 줄 끝은
      안 셈), 연석 넘음, 참 이웃 핑키와 닿음, 끝 오차.
      추종 오차는 넣지 않음 (시뮬 끝 오차 1~3 mm, 추정).
좌표: 참 칸 = 원점, +x = 진행 방향, +y = 차선 쪽 (Slot side +1).
      로봇 멈춘 자세 = (-stop_ahead, lane_off, 0).
실행: python3 tools/learn/outcome_table.py  (4 코어 약 7 분) -> runs/learn/outcome_table.json
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import itertools  # 격자
import json  # 표 저장
import os  # 경로
import sys  # 패키지 경로
import time  # 시간
from multiprocessing import Pool  # 병렬

# --- 외부 라이브러리 ---------------------------------------------------------------
import numpy as np  # 점

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE, os.path.join(HERE, '../../src/pinky_wall_parking_maneuver')]
from cand_outcome import TABLE  # noqa: E402  (표 저장 위치)
from par_env import load_cfg  # noqa: E402
from pinky_wall_parking_maneuver.car_path import CarParams  # noqa: E402
from pinky_wall_parking_maneuver.obstacles import (  # noqa: E402
    Obb,
    ObsParams,
    Obstacles,
    pose_collides,
    robot_obb,
)
from pinky_wall_parking_maneuver.slot_lines import line_intrusion  # noqa: E402
from pinky_wall_parking_maneuver.slot_neighbors import neighbor_boxes  # noqa: E402
from pinky_wall_parking_maneuver.slot_parallel import (  # noqa: E402
    Slot,
    SlotParams,
    plan_area,
    plan_inside,
    plan_slot_parallel,
)

CFG = load_cfg()
TB, OP, CP = CFG['table'], ObsParams(), CarParams()
L, W = CFG['row']['slot_size']


def occ_cells(states):
    """Return lidar-like cells (outline of a centered Pinky) in occupied neighbors."""
    hl, hw = TB['pinky_half']
    ring = [(x, y) for x in np.arange(-hl, hl + 1e-9, TB['cell']) for y in (-hw, hw)]
    ring += [(x, y) for y in np.arange(-hw, hw + 1e-9, TB['cell']) for x in (-hl, hl)]
    return [
        (sx * L + x, y)
        for sx, st in zip((-1, 1), states, strict=True)
        if st == 1
        for x, y in ring
    ]


def sp_for(states, gear):
    ends = tuple(
        k for k, st in zip((-1, 1), states, strict=True) if st == -1
    )  # 줄 끝 = 이웃 칸 없음
    return SlotParams(
        length=L,
        width=W,
        keep_lines=True,
        line_margin=TB['line_margin'],
        tol_x=TB['tol_x'],
        entry_gear=gear,
        style='multi',
        open_ends=ends,
    )


def one(job):
    """Plan with the measured slot (ea, ec) and judge the path on the true slot."""
    scene, gear, ea, ec = job
    states = TB['scenes'][scene]
    sp, true = sp_for(states, gear), Slot(0.0, 0.0, 0.0, 1)
    meas = Slot(ea / 1000, ec / 1000, 0.0, 1)
    occ = occ_cells(states)
    nbs, _ = neighbor_boxes(occ, meas, sp)
    start = (-TB['stop_ahead'], TB['lane_off'], 0.0)
    t, why = time.time(), {}
    inside = plan_inside(meas, nbs, OP, sp)
    gears = plan_slot_parallel(
        start, meas, nbs, plan_area(start, meas, sp), CP, OP, sp, why=why, inside=inside
    )
    out = {'scene': scene, 'gear': gear, 'ea_mm': ea, 'ec_mm': ec, 'plan_s': 0.0}
    out['plan_s'] = round(time.time() - t, 2)
    if not gears:
        return dict(out, plan_fail=True, reason=why.get('reason'))
    pts = [p[:3] for g, _ in gears for p in g]
    hl, hw = TB['pinky_half']
    pinky = Obstacles(
        boxes=[
            Obb(sx * L, 0.0, 0.0, hl, hw)
            for sx, st in zip((-1, 1), states, strict=True)
            if st == 1
        ]
    )  # 참 이웃 핑키 (여유 없음)
    curb = min(
        min(y for _, y in robot_obb(p, OP).corners()) + W / 2 for p in pts
    )  # 연석 선까지 (+ 안쪽)
    end = pts[-1]
    return dict(
        out,
        plan_fail=False,
        gears=len(gears),
        intr_mm=round(max(line_intrusion(p, true, sp, OP) for p in pts) * 1000, 2),
        curb_mm=round(max(0.0, -curb) * 1000, 2),
        hit=any(pose_collides(p, pinky, OP) for p in pts),
        end_x_mm=round((end[0] + sum(OP.body_x) / 2) * 1000, 2),
        end_y_mm=round(end[1] * 1000, 2),
    )


def main():
    jobs = list(itertools.product(TB['scenes'], (1, -1), TB['ea_mm'], TB['ec_mm']))
    rows, t0 = [], time.time()
    with Pool() as pool:
        for i, r in enumerate(pool.imap_unordered(one, jobs), 1):
            rows.append(r)
            if i % 10 == 0 or i == len(jobs):
                print(f'[{i}/{len(jobs)}] {time.time() - t0:.0f} s', flush=True)
    os.makedirs(os.path.dirname(TABLE), exist_ok=True)
    with open(TABLE, 'w') as f:
        json.dump(sorted(rows, key=lambda r: tuple(map(str, r.values()))), f, indent=0)


if __name__ == '__main__':
    main()
