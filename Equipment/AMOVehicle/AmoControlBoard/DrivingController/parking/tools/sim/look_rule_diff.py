"""tools/sim/look_rule_diff.py - 칸 판정 규칙을 바꾸기 전에 녹화로 바뀌는 판정을 세어 보는 도구 (읽기만)

역할: 시뮬 묶음 폴더 (run_cases.sh 의 <조건>_<회>_bag) 마다 lot_drive 가 줄을 고른 순간 (기록 decision 의
      look: 출발 전 서서 보기 = 줄마다 빈 칸 목록, 가운데 주행 / U 턴 = 칸마다 상태) 까지의 스캔을 노드와 같은
      라이다 (lane_look_check.Feed) 로 다시 쌓고, 본 줄의 칸마다
        - 예전 규칙 (약한 반사 무시) 과 지금 규칙 (lot_look.RowLook.state: 칸 안 min_hits 장 미만 격자 = 모름)
        - 기록 (노드 판정) 과 예전 규칙이 같은지 (재현 확인)
      를 비교한다. 정답 = 조건 이름의 빈 칸 (예 P1_P3_f = P1, P3 빈 칸, full = 모두 주차, N7_exit = N7).
      바뀐 판정은 "free -> unseen" 뿐이어야 하고, 정답이 빈 칸인데 바뀌면 (빈 칸을 놓칠 수 있음) 따로 셈.
- 한계: 판정이 바뀐 뒤의 주행 (더 달리며 보기) 은 흉내 못 냄 = 기록된 순간의 판정만 비교
실행 (WSL, ROS·install source 뒤):
  python3 tools/sim/look_rule_diff.py runs/center runs/rows_old
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import json  # 기록
import re  # 조건 이름
import sys  # 인자
from pathlib import Path  # 폴더

# --- 외부 라이브러리 ---------------------------------------------------------------
import numpy as np  # 빈 격자

# --- 이 폴더 -----------------------------------------------------------------------
from lane_look_check import MAP, Feed, odom_pose, read  # 녹화 읽기, 스캔 넣기

# --- 이 저장소 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.lot_look import (
    LaneLook,
    RowLook,
    slot_boxes,
)  # 칸 보기
from pinky_wall_parking_maneuver.lot_map import load_lot  # 지도
from pinky_wall_parking_maneuver.obstacles import ObsParams  # 노드와 같은 값
from pinky_wall_parking_maneuver.pose_math import compose, pose_at, relative  # 자세

LOT = load_lot(Path(MAP), 0.4)  # 칸 자리만 씀 (출발 자리 무관)


def truth(tag):
    """Return the free slot names of a case tag (N1_A_f -> {N1, A}, full -> {})."""
    return set() if tag == 'full' else set(tag.split('_')[:-1])


def judge(look, rec, hist):
    """Return [(row, slot, recorded, old, new)] for the rows of the decision rec."""
    t, pose = rec['t'], tuple(rec['pose'])
    odom = pose_at(hist, t, hist[-1][1:])
    cells = look.cells()
    old = (cells[0], np.zeros((0, 2)))  # 예전 규칙: 약한 반사 무시
    out = []
    for row, said in rec['decision']['look'].items():
        for slot, b in slot_boxes(LOT, row, pose[2]):
            if isinstance(said, list):  # 서서 보기: 빈 칸 목록만 남김
                got = 'free' if slot in said else 'not free'
            else:
                got = said.get(slot)
            c = compose(odom, relative(pose, b[:3]))  # lot_base.to_odom 과 같은 계산
            a, n = look.state(old, c, b[3], b[4]), look.state(cells, c, b[3], b[4])
            out.append((row, slot, got, a, n))
    return out


def bag_diff(path):
    """Return (tag, [(t, row, slot, recorded, old, new)]) of one bag folder."""
    tag = re.sub(r'_\d+_bag$', '', path.name)
    m = read(str(path))
    hist = [odom_pose(x) for x in m['/odom']]
    recs = [json.loads(x.data) for x in m['/lot_drive/debug']]
    picks = [r for r in recs if 'look' in r.get('decision', {})]
    moving = any(
        isinstance(v, dict) for r in picks for v in r['decision']['look'].values()
    )
    look, feed, out = (
        (LaneLook if moving else RowLook)(ObsParams()),
        Feed(m, hist, 'real_c1'),
        [],
    )
    for rec in picks:
        feed.to(look, rec['t'])
        out += [(rec['t'], *j) for j in judge(look, rec, hist)]
    return tag, out


def main():
    bags = sorted(p for d in sys.argv[1:] for p in Path(d).glob('*_bag'))
    total = {'judged': 0, 'replay differs': 0, 'changed': 0, 'changed, truth free': 0}
    for i, p in enumerate(bags, 1):
        tag, rows = bag_diff(p)
        free = truth(tag)
        bad = [
            r
            for r in rows
            if (r[3] == 'free') != (r[4] == 'free')
            or (r[3] not in ('free', 'not free') and r[3] != r[4])
        ]
        moved = [r for r in rows if r[4] != r[5]]
        total['judged'] += len(rows)
        total['replay differs'] += len(bad)
        total['changed'] += len(moved)
        total['changed, truth free'] += sum(r[2] in free for r in moved)
        print(
            f'[{i}/{len(bags)}] {p.parent.name}/{p.name}: judged {len(rows)}, '
            f'replay differs {len(bad)}, changed {len(moved)}',
            flush=True,
        )
        for t, row, slot, got, a, n in moved:
            mark = 'TRUTH FREE (!)' if slot in free else 'truth parked'
            print(
                f'    t {t:.2f} {row}:{slot} record {got}, old {a} -> new {n} ({mark})'
            )
        for t, row, slot, got, a, _ in bad:
            print(
                f'    replay differs: t {t:.2f} {row}:{slot} record {got}, old rule {a}'
            )
    print('total', total)


if __name__ == '__main__':
    main()
