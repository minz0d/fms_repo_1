#!/usr/bin/env python3
"""tools/learn/slot/replay_compare.py - 실물 녹화를 룰과 선 픽셀 모델로 다시 돌려 비교한 표

역할: bag 마다 탐색 구간을 두 번 다시 돌린다 (tools/real/search_eval.run = 탐색 노드와 같은 계산): 선 칸
      고르기가 룰인 것과 모델인 것 (탐색 파라미터 line_model 만 다름, 그 뒤 선 맞춤·칸 조립·확정은 같음).
      주행마다 결과 (DONE = 칸 확정), 걸린 시간, 처리한 영상 수, 칸 위치·크기, 끝난 이유, 룰과 모델의 칸 위치
      차, 그 주행에서 원래 넘긴 칸 (/slot_parallel/goal) 과의 차를 적는다.
출력: 화면 (bag 마다 한 줄) + <out>/replay_<날짜시각>.md (표 + 요약)
실행: cd ~/pinky_learn_ws && source install/setup.bash &&
      python3 tools/learn/slot/replay_compare.py MODEL.onnx ~/real_bags/2026*
      (MODEL.onnx 예: runs/learn/slot/models/real100/model.onnx, 옆에 model.json 필요)
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import math  # 거리
import os  # 경로
import sys  # 인자
import time  # 파일 이름

# --- 로컬 ---------------------------------------------------------------------
from synth_data import REPO, load_cfg  # 저장소 경로 (src 경로도 넣음), 설정

sys.path.insert(0, os.path.join(REPO, 'tools/real'))
from bag_decode import load  # noqa: E402  bag 읽기
from pinky_wall_parking_maneuver.pose_math import relative  # noqa: E402
from search_eval import run  # noqa: E402  탐색 다시 돌리기
from search_eval_args import parser  # noqa: E402  라이다 장착 각도 기본값

MM = 1000.0  # m -> mm
COLS = ['주행', '원래', '방식', '결과', '시간 s', '영상', '칸 x', '칸 y', '길이', '폭']
COLS += ['끝난 이유', '룰-모델 mm', '원래-이것 mm']


def replay(ev, tfs, cam, model):
    """Replay one search (model '' = rule); return its result dict + frames."""
    n = [0]

    def each(core, rgb, odom):
        n[0] += 1

    yaw = parser().get_default('laser_yaw')
    r = run(ev, tfs, cam, False, yaw, each=each, p={'line_model': model})
    return {**r, 'frames': n[0]}


def gap(a, b):
    """Return the distance text (mm) of two slot centres, '-' when one is missing."""
    if a is None or b is None:
        return '-'
    return f'{math.hypot(a[0] - b[0], a[1] - b[1]):.0f}'


def centre(r):
    """Return the confirmed slot centre in mm, None when not confirmed."""
    return (r['slot_x_mm'], r['slot_y_mm']) if r['result'] == 'DONE' else None


def bag_rows(bag, cam, model):
    """Return the table lines (rule, model) of one bag; [] when it has no search."""
    ev, tfs = load(bag)
    if not any(s == 'CRUISE' for _, s in ev['search']):
        return []
    rule, mod = replay(ev, tfs, cam, ''), replay(ev, tfs, cam, model)
    orig = None  # 그 주행에서 원래 넘긴 칸 (탐색 시작 기준, mm)
    if ev['goal']:
        g = relative(rule['start'], ev['goal'][-1][1])
        orig = (g[0] * MM, g[1] * MM)
    rows = []
    for name, r in (('룰', rule), ('모델', mod)):
        c = centre(r)
        rows.append(
            [
                os.path.basename(bag),
                'goal' if orig else '-',
                name,
                r['result'],
                r.get('t_s', '-'),
                r['frames'],
                r.get('slot_x_mm', '-'),
                r.get('slot_y_mm', '-'),
                r.get('length_mm', '-'),
                r.get('width_mm', '-'),
                r.get('src', f'후보 {r.get("hits", 0)}'),
                gap(centre(rule), centre(mod)),
                gap(orig, c),
            ]
        )
    return rows


def summary(rows):
    """Return the summary lines: confirmed runs and mean time / frames per method."""
    out = []
    for name in ('룰', '모델'):
        mine = [r for r in rows if r[2] == name]
        done = [r for r in mine if r[3] == 'DONE']
        want = [r for r in mine if r[1] == 'goal']  # 원래 주행이 칸을 넘긴 것
        hit = [r for r in want if r[3] == 'DONE']
        t = sum(r[4] for r in done) / max(len(done), 1)
        f = sum(r[5] for r in done) / max(len(done), 1)
        out.append(
            f'- {name}: 확정 {len(done)}/{len(mine)}, 원래 칸을 넘긴 주행 중 확정 '
            f'{len(hit)}/{len(want)}, 확정까지 평균 {t:.1f} s·영상 {f:.1f} 장'
        )
    return out


def main(model, bags):
    cfg = load_cfg()
    cam, rows = os.path.join(REPO, cfg['camera_file']), []
    model = os.path.abspath(os.path.expanduser(model))
    for i, bag in enumerate(bags, 1):
        bag = os.path.expanduser(bag).rstrip('/')
        head = f'[{i}/{len(bags)}] {os.path.basename(bag)}:'
        try:
            new = bag_rows(bag, cam, model)
        except SystemExit as e:  # 읽을 수 없는 bag (odom 없음 등): 적고 다음으로
            print(head, f'SKIP ({e})', flush=True)
            continue
        rows += new
        text = ' / '.join(f'{r[2]} {r[3]} {r[4]} s ({r[10]})' for r in new)
        print(head, text or '탐색 없음', flush=True)
    lines = ['| ' + ' | '.join(COLS) + ' |', '|' + '---|' * len(COLS)]
    lines += ['| ' + ' | '.join(str(v) for v in r) + ' |' for r in rows]
    text = '\n'.join([f'모델: {model}', '', *summary(rows), '', *lines])
    print(text)
    path = os.path.join(REPO, cfg['out'], time.strftime('replay_%Y%m%d_%H%M.md'))
    with open(path, 'w') as f:
        f.write(text + '\n')
    print(f'저장: {path}')


if __name__ == '__main__':
    main(sys.argv[1], sys.argv[2:])
