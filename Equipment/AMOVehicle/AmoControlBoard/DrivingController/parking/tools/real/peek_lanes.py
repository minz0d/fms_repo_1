#!/usr/bin/env python3
"""tools/real/peek_lanes.py

peek_rows_check 의 차로 선을 노드처럼 본 화살표 선으로 (읽기만)

역할: 노드 (lot_free_peek.see_lines) 는 줄 판단의 옆 거리를 지도 차로가 아니라 본 화살표 선
      (free_arrow 기록의 seen = 꼬리, 머리, 지도 좌표) 에서 잼. 화살표가 지도와 비틀려 있으면 (실물
      12-17 final_P5_x2_7: 입구 1.81 도) 지도 차로 기준 도구와 노드의 옆 거리가 장마다 다름.
방법: 꺾음 0 번 = ENTER 선, 2 번 (출구 쪽으로 꺾는 화살표) = TO_EXIT 선. 없는 차로는 지도 차로 그대로.
실행: 라이브러리 (peek_rows_check --arrows)
"""

# --- 외부 라이브러리 ---------------------------------------------------------------
import numpy as np  # 벡터

STATES = {0: 'ENTER', 2: 'TO_EXIT'}  # 화살표 기록의 꺾음 수 -> 그 화살표 선을 쓰는 차로


def arrow_lanes(debug, lanes):
    """Return lanes {state: (point, unit)} with the seen arrow lines put in."""
    out = dict(lanes)
    for r in debug:
        state = STATES.get(r.get('turns')) if r.get('event') == 'free_arrow' else None
        if state and r.get('seen'):
            tail, head = (np.asarray(q, float) for q in r['seen'])
            d = head - tail
            out[state] = (tuple(tail), tuple(d / np.linalg.norm(d)))
    return out
