#!/usr/bin/env python3
"""tools/real/perp_divs_check.py

실물 직각 탐색 노드가 장마다 본 칸 쪽 나눔 선 (입구 끝·뒤 끝) 과 칸 후보를 녹화에서 그대로 꺼내 보기 (읽기만)

역할: 재생 (perp_eval) 이 아니라 노드 기록 (/perp_search_<줄>/debug 의 image 기록) 을 읽는다. 장마다 한 줄:
      시각 (탐색 시작부터 s), 처리 지연 (t - 영상 시각), 로봇 지도 x, 후보·빈 칸 수, 고른 칸 (지도 x, y),
      장 수, 퍼짐 mm, 입구 선 지도 y, 그리고 지도 x 범위 안의 나눔 선마다 "x:입구 끝 y~뒤 끝 y" (지도 m).
      지도 좌표 = lot_drive/debug 의 search_start (3b) 자세에 탐색 기준 값을 합친 것.
실행: cd ~/pinky_wall_parking &&
      python3 tools/real/perp_divs_check.py <bag> [--row N] [--x0 0.55 --x1 1.10]
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import argparse  # 인자
import glob  # mcap 파일
import json  # 기록 풀기
import math  # 각도
import os  # 경로
import sys  # 같은 폴더 도구 경로

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from bag_decode import perp_start  # noqa: E402
from bag_msgs import dec_string  # noqa: E402
from bag_read import read_mcap  # noqa: E402


def to_map(start, x, y):
    """Return the map point of the search-frame point (x, y)."""
    sx, sy, sa = start
    return sx + x * math.cos(sa) - y * math.sin(sa), sy + x * math.sin(
        sa
    ) + y * math.cos(sa)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('bag')
    ap.add_argument('--row', default='N')
    ap.add_argument('--x0', type=float, default=0.55)  # 보일 나눔 선 지도 x 범위
    ap.add_argument('--x1', type=float, default=1.10)
    a = ap.parse_args()
    t0, start, _ = perp_start(a.bag)
    side = -1 if a.row == 'N' else 1  # perp_search_N side -1, P +1 (노드 준비 로그)
    topic = f'/perp_search_{a.row}/debug'
    recs = [
        json.loads(dec_string(d))
        for f in sorted(glob.glob(os.path.join(a.bag, '*.mcap')))
        for _, _, d in read_mcap(f, {topic})
    ]
    print(f'[divs] 시작 지도 자세 {start}, 기록 {len(recs)} 개 ({topic})')
    for r in recs:
        if r.get('event') != 'image':
            continue
        rx = to_map(start, *r['robot'][:2])[0]
        divs = []
        for x, qn, qf in r.get('divs') or []:
            (mx, yn), (_, yf) = (
                to_map(start, x, -side * qn),
                to_map(start, x, -side * qf),
            )
            if a.x0 <= mx <= a.x1:
                divs.append(f'{mx:.3f}:{yn:.3f}~{yf:.3f}')
        best = r.get('best')
        bx, by = to_map(start, *best) if best else (0.0, 0.0)
        b = f'({bx:.3f}, {by:.3f})' if best else '-'
        ent = r.get('entrance')
        lag = r['t'] - r['img'] if r.get('img') else float('nan')
        print(
            f'[divs] {r["t"] - t0:5.1f} s lag {lag:4.2f} x {rx:.3f} cands '
            f'{r.get("cands")} free {r.get("free")} best {b} hits {r.get("hits", "-")} '
            f'spread {1000 * (r.get("spread") or 0):.1f} ent_y '
            f'{"-" if not ent else f"{ent[1]:.3f}"} | ' + ' '.join(divs),
            flush=True,
        )


if __name__ == '__main__':
    main()
