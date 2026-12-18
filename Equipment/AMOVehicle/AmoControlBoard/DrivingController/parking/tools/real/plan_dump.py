#!/usr/bin/env python3
"""tools/real/plan_dump.py - bag 에서 주차 계획 입력 (칸, 이웃, 로봇 자세) 을 한 줄 JSON 으로 꺼내기

역할: 주차 계획이 실패한 회차를 다른 PC 에서 다시 계산해 볼 수 있게, 탐색이 넘긴 칸
      (goal, goal_size), 칸 둘레 물체 격자 (goal_occ), 그때와 그 뒤 로봇 자세 (odom),
      탐색·주차 상태 변화를 JSON 한 줄로 낸다. 값은 odom 좌표 (m, rad). ROS 없이 동작 (bag_decode).
실행: python3 tools/real/plan_dump.py ~/bags/<bag 폴더>          (화면의 JSON 한 줄을 그대로 전달)
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import json  # 출력
import os  # 경로
import sys  # 인자, 같은 폴더 도구 경로

# --- 외부 라이브러리 ---------------------------------------------------------------
import numpy as np  # 배열

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from bag_decode import load, odom_at  # noqa: E402


def r3(v):
    return [round(float(x), 4) for x in v]


def main():
    bag = os.path.expanduser(sys.argv[1]).rstrip('/')
    ev, _ = load(bag)
    if not ev['goal']:
        raise SystemExit('goal 없음: 탐색이 칸을 넘기지 않은 bag')
    od = np.array(ev['odom'])
    od[:, 3] = np.unwrap(od[:, 3])
    t, goal = ev['goal'][-1]
    out = {
        'bag': os.path.basename(bag),
        'goal': r3(goal),
        'size': r3(ev['size'][-1][1][:2]) if ev['size'] else None,
        'pose_at_goal': r3(odom_at(od, t)),
        'pose_1s_later': r3(odom_at(od, t + 1.0)),
        'occ': [r3(c) for c in (ev['occ'][-1][1] if ev['occ'] else [])],
        'search': [(round(ts - t, 1), s) for ts, s in ev['search']],
        'park': [(round(ts - t, 1), s) for ts, s in ev['park']],
    }
    print(json.dumps(out, separators=(',', ':')))


if __name__ == '__main__':
    main()
