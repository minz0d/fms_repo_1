#!/usr/bin/env python3
"""tools/learn/slot/seg_eval.py - 선 픽셀 모델과 룰을 같은 평가 자료로 비교한 표 (시뮬 + 장소별 실물)

역할: 모델마다 (TAG) 시뮬 val 에서 선 판정 기준값을 고르고 (F1 이 가장 큰 값), 그 값으로
      1. 시뮬 val 표: 정밀·재현·F1, 계산 시간 (model.onnx 를 cv2.dnn CPU 로 = 메인 PC 와 같은 방식)
      2. 장소마다 실물 표: 그 장소의 평가 전용 주행 (config real.hold, 어느 모델도 학습에 안 쓴 주행) 에서
         정밀·재현·F1, 선 없는 곳의 가짜 선 칸 (장당), 룰과 같은 비율. 정답 = 도면 정답 (label_map) 이라
         룰도 같은 기준으로 잼. 모델 줄에는 그 장소가 "본 장소" (학습에 그 장소의 다른 주행을 씀) 인지
         "처음 보는 장소" 인지 적음 (models/<TAG>/train.json).
출력: 화면 표 + <out>/eval_<날짜시각>.md + 모델 옆 model.json (기준값 thr, 크기 배수 mult, 입력 격자 shape)
실행: python3 tools/learn/slot/seg_eval.py TAG [TAG ...]
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import glob  # 파일 찾기
import json  # 모델 옆 설정
import os  # 경로
import sys  # 인자
import time  # 파일 이름

# --- 외부 라이브러리 ---------------------------------------------------------------
import numpy as np  # 배열
import torch  # 모델

# --- 로컬 ---------------------------------------------------------------------
from seg_data import load, real_files
from seg_model import SegNet, multiple
from seg_score import cells, counts, onnx_ms, predict, score
from synth_data import REPO, load_cfg, side_file

SIM_COLS = ['방식', '기준값', '정밀', '재현', 'F1', 'ms/장']
SITE_COLS = ['방식', '이 장소', '정밀', '재현', 'F1', '가짜 선 칸/장', '룰과 같음']


def table(cols, rows):
    """Return the markdown lines of a table."""
    lines = ['| ' + ' | '.join(cols) + ' |', '|' + '---|' * len(cols)]
    return lines + ['| ' + ' | '.join(str(v) for v in r) + ' |' for r in rows]


def trained_on(out):
    """Return the sites a model was trained on (train.json; [] if none or no file)."""
    path = os.path.join(out, 'train.json')
    if not os.path.exists(path):
        return []
    with open(path) as f:
        return json.load(f)['sites']


def site_row(tag, seen, pred, d, ignore):
    """Return one line of a site table: scores of bool prediction pred on runs d."""
    both, either = np.sum(pred & d['rule']), np.sum(pred | d['rule'])
    n = len(d['label'])
    agree = f'{both / max(either, 1):.3f}'
    return [tag, seen, *cells(counts(pred, d['label'], ignore), n), agree]


def load_model(out, widths, dev):
    """Return the best model of folder out, in eval mode."""
    model = SegNet(widths).to(dev).eval()
    model.load_state_dict(torch.load(os.path.join(out, 'best.pt'), map_location=dev))
    return model


def pick_thr(prob, label, ec, ignore):
    """Return the candidate threshold with the best F1 of prob against label."""
    cands = np.linspace(*ec['thresholds'][:2], int(ec['thresholds'][2]))
    return max(cands, key=lambda t: score(counts(prob >= t, label, ignore))[2])


def main(tags):
    cfg = load_cfg()
    tc, ec, rc, ignore = cfg['train'], cfg['eval'], cfg['real'], cfg['label']['ignore']
    root = os.path.join(REPO, cfg['out'])
    dev = 'cuda' if torch.cuda.is_available() else 'cpu'
    sim = load(sorted(glob.glob(os.path.join(root, 'synth', 'val_*.npz'))))
    files = {s: real_files(root, rc, [s], 'eval') for s in rc['sites']}
    real = {s: load(f) for s, f in files.items() if f}  # 평가 주행이 있는 장소만
    sim_rows = [['룰', '-', *cells(counts(sim['rule'], sim['label'], ignore)), '-']]
    site_rows = {
        s: [site_row('룰', '-', d['rule'], d, ignore)] for s, d in real.items()
    }
    mult = multiple(tc['widths'])
    h, w = sim['gray'].shape[1:]
    shape = (h + -h % mult, w + -w % mult)
    for tag in tags:
        out = os.path.join(root, 'models', tag)
        model = load_model(out, tc['widths'], dev)
        ps = predict(model, sim, mult, tc['batch'], dev)
        thr = pick_thr(ps, sim['label'], ec, ignore)
        onnx = os.path.join(out, 'model.onnx')
        with open(side_file(onnx), 'w') as f:  # 실행 (vision line_model) 이 읽는 값
            json.dump({'thr': float(thr), 'mult': mult, 'shape': shape}, f)
        ms = onnx_ms(onnx, (2, *shape), ec['time_runs'])
        sim_c = counts(ps >= thr, sim['label'], ignore)
        sim_rows.append([tag, f'{thr:.2f}', *cells(sim_c), ms])
        seen = trained_on(out)
        for s, d in real.items():
            pred = predict(model, d, mult, tc['batch'], dev) >= thr
            mark = '본 장소' if s in seen else '처음 보는 장소'
            site_rows[s].append(site_row(tag, mark, pred, d, ignore))
        print(f'[eval] {tag} 끝 (학습 장소 {seen or "없음"})', flush=True)
    text = [f'## 시뮬 val {len(sim["label"])} 장', '', *table(SIM_COLS, sim_rows)]
    for s, d in real.items():
        runs = ', '.join(os.path.basename(f)[:-4] for f in files[s])
        text += [
            '',
            f'## 실물 {s}: 평가 전용 주행 {len(files[s])} 개, {len(d["label"])} 장',
        ]
        text += [
            f'주행: {runs}. 정답 = 도면 정답.',
            '',
            *table(SITE_COLS, site_rows[s]),
        ]
    text = '\n'.join(text)
    print(text)
    path = os.path.join(root, time.strftime('eval_%Y%m%d_%H%M.md'))
    with open(path, 'w') as f:
        f.write(text + '\n')
    print(f'저장: {path}')


if __name__ == '__main__':
    main(sys.argv[1:])
