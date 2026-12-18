#!/usr/bin/env python3
"""tools/real/arrow_window_check.py

화살표가 보일 자리를 지날 때 화살표 노드가 영상을 몇 장, 언제 풀었는지 보기 (읽기만)

역할: 화살표 한 바퀴 실물에서 화살표를 늦게 처음 봤을 때 (확정 못 함), 영상이 PC 에 늦게·띄엄띄엄 왔는지
      (통신·카메라), 와 있었는데 노드가 늦게 풀었는지, 풀었는데 화살표를 못 찾았는지 가린다.
방법: bag 의 /camera/image_raw/compressed (받은 시각, 찍힌 시각), /lot_arrow/lines (노드가 푼 영상마다:
      찍힌 시각 t + 그때 odom 자세), /lot_arrow/seen (본 화살표: t, left, 꼬리·머리 odom) 을
      --from ~ --to (lot_drive 기록의 t 와 같은 시각, s) 안에서 시각 순으로 한 줄씩. 늦음 = 받은 시각 - 찍힌 시각.
실행: cd ~/pinky_arrow_check && source install/setup.bash &&
      PYTHONNOUSERSITE=1 python3 tools/real/arrow_window_check.py ~/bags/<녹화 폴더>
        --from T0 --to T1
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import argparse  # 인자
import glob  # mcap 파일
import json  # 기록 풀기
import os  # 경로
import sys  # 같은 폴더 도구 경로

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from bag_msgs import dec_string  # noqa: E402
from bag_read import Cdr, read_mcap  # noqa: E402

IMAGE = '/camera/image_raw/compressed'
LINES, SEEN = '/lot_arrow/lines', '/lot_arrow/seen'


def rows(bag, t0, t1):
    """Return [(time, text)] of the three topics between t0 and t1 (stamp time)."""
    out = []
    for f in sorted(glob.glob(os.path.join(bag, '*.mcap'))):
        for topic, got, d in read_mcap(f, {IMAGE, LINES, SEEN}):
            if topic == IMAGE:
                t = Cdr(d).header()[0]
                if t0 <= t <= t1:
                    out.append((t, f'영상 도착 늦음 {got - t:.3f} s'))
                continue
            r = json.loads(dec_string(d))
            t = r.get('t')
            if t is None or not t0 <= t <= t1:
                continue
            late = f'(노드 처리 늦음 {got - t:.3f} s)'
            if topic == LINES:
                pose = [round(v, 3) for v in r.get('robot', [])]
                out.append(
                    (t, f'노드 풀음 자세 {pose} 선 {len(r.get("lines", []))} {late}')
                )
            else:
                out.append(
                    (
                        t,
                        f'화살표 봄 left {r["left"]} 꼬리 {r["tail"]} 머리 {r["head"]} {late}',
                    )
                )
    return sorted(out)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('bag')
    ap.add_argument('--from', dest='t0', type=float, required=True)
    ap.add_argument('--to', dest='t1', type=float, required=True)
    a = ap.parse_args()
    got = rows(a.bag, a.t0, a.t1)
    prev = None
    for t, text in got:
        gap = '' if prev is None else f'+{t - prev:.3f}'
        print(f'[win] {t - a.t0:7.3f} {gap:>7} {text}')
        prev = t
    kinds = {
        k: sum(k in x for _, x in got) for k in ('영상 도착', '노드 풀음', '화살표 봄')
    }
    print(f'[win] {a.t1 - a.t0:.1f} s 구간: {kinds}')


if __name__ == '__main__':
    main()
