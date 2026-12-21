#!/usr/bin/env python3
"""tools/check/bag_case.py - 저장된 실물 bag 하나를 지금 코드로 다시 계산 (탐색 재생 + 주차 경로 계획)

역할: 전체 재확인 시험 (regress.py) 의 bag 부분. bag 하나마다
      1. 탐색: tools/real/search_eval.run (노드와 같은 SearchCore, 표준 방식) -> DONE / NONE /
         FAIL, 확정한 칸 (출발 기준 mm)
      2. 계획: 그때 탐색이 넘긴 칸 (goal, goal_size), 물체 격자 (goal_occ), 멈춘 뒤 로봇 자세로 주차 경로를 다시 계획
               (slot_neighbors -> plan_inside -> plan_slot_parallel, 주차 노드 plan 과 같은 순서)
               -> ok (기어 수) / failed
      을 내고, 그때 실제 결과 (탐색·주차 상태 토픽의 마지막 값) 와 나란히 적는다.
      계획 조건 = 실물 launch (style multi, keep_lines, line_margin 0.006). 진입 기어는 bag 이름의 _r_
      = 후진, 그 밖 = 전진. odom / mcap 이 없는 폴더, 탐색 시작이 없는 bag 은 건너뜀 (verdict skip).
실행: 라이브러리 (regress.py 가 호출)
"""

# --- 표준 라이브러리 --------------------------------------------------------------
import os
import sys
import time
from dataclasses import replace

# --- 외부 라이브러리 --------------------------------------------------------------
import numpy as np

REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, os.path.join(REPO, 'tools', 'real'))
from bag_decode import (  # noqa: E402
    load,  # noqa: E402  bag 읽기
    odom_at,  # noqa: E402  시각 t 의 odom
)
from pinky_wall_parking_maneuver.car_path import CarParams  # noqa: E402
from pinky_wall_parking_maneuver.obstacles import ObsParams  # noqa: E402
from pinky_wall_parking_maneuver.slot_neighbors import neighbor_boxes  # noqa: E402
from pinky_wall_parking_maneuver.slot_parallel import (  # noqa: E402
    Slot,  # noqa: E402
    SlotParams,  # noqa: E402
    plan_area,  # noqa: E402
    plan_inside,  # noqa: E402
    plan_slot_parallel,  # noqa: E402
)
from search_eval import run as replay  # noqa: E402  탐색 재생

CAM = os.path.join(REPO, 'src/pinky_wall_parking_vision/config/camera_pinky1.yaml')
FINAL = ('DONE', 'FAIL', 'STOP')  # 끝 상태 (상태 글의 첫 낱말)


def last_state(seq):
    """Return the last final state (first word) in a (time, text) state list, or '-'."""
    return next(
        (s.split()[0] for _, s in reversed(seq) if s.split() and s.split()[0] in FINAL),
        '-',
    )


def plan(ev, name):
    """Plan the parking path again from the goal the search handed over in the bag;
    return a short text.
    """
    if not ev['goal'] or not ev['size']:
        return 'no goal'
    t, goal = ev['goal'][-1]
    od = np.array(ev['odom'])
    od[:, 3] = np.unwrap(od[:, 3])
    start = tuple(odom_at(od, t + 1.0))  # 멈춘 뒤 자세 (주차 노드 settle 뒤)
    occ = [c[:2] for c in ev['occ'][-1][1]] if ev['occ'] else []
    cp, op, why, t0 = CarParams(), ObsParams(), {}, time.time()
    sp = replace(
        SlotParams(),
        length=ev['size'][-1][1][0],
        width=ev['size'][-1][1][1],
        style='multi',
        entry_gear=-1 if '_r_' in name else 1,
        keep_lines=True,
        line_margin=0.006,
    )
    slot = Slot(*goal, 1)
    nbs, _ = neighbor_boxes(occ, slot, sp)
    gears = plan_slot_parallel(
        start,
        slot,
        nbs,
        plan_area(start, slot, sp),
        cp,
        op,
        sp,
        why=why,
        inside=plan_inside(slot, nbs, op, sp),
    )
    res = f'ok gears {len(gears)}' if gears else f'failed ({why.get("reason")})'
    return f'{res}, occ {len(occ)}, {time.time() - t0:.0f} s'


def one(bag):
    """Return the result row of one bag folder for regress.py."""
    name = os.path.basename(bag.rstrip('/'))
    row = {'kind': 'bag', 'name': name, 'verdict': 'skip'}
    try:
        ev, tfs = load(bag)
        if not any(s == 'CRUISE' for _, s in ev['search']):
            return {**row, 'info': 'no search start (CRUISE)'}
        r = replay(ev, tfs, CAM, False, -2.2)
        was = f'then search {last_state(ev["search"])} park {last_state(ev["park"])}'
        return {
            **row,
            'verdict': r['result'],
            'x_mm': r.get('slot_x_mm', ''),
            'y_mm': r.get('slot_y_mm', ''),
            'info': f'{was} | {r.get("src", "")} hits {r.get("hits", "")} gap '
            f'{r.get("min_gap_mm", "")} '
            f'guard {"yes" if r.get("guard") else "no"} | plan {plan(ev, name)}',
        }
    except (SystemExit, Exception) as exc:  # 읽기 실패 (odom 없음 등) = 건너뜀
        return {**row, 'info': f'{type(exc).__name__}: {exc}'[:120]}
