#!/usr/bin/env python3
"""tools/learn/slot/seg_eval.py - 선 픽셀 모델과 룰을 같은 평가 자료로 비교한 표

역할: 모델마다 (TAG) 시뮬 val 에서 선 판정 기준값을 고르고 (F1 이 가장 큰 값), 그 값으로 시뮬 val 과 평가 날짜
      실물 주행 (config real.eval_days) 의 칸 단위 점수를 룰과 나란히 낸다. 실물 "선" 정답은 룰이 본 선이라
      실물 재현율은 룰에 유리함 -> 실물은 "선 없는 곳의 가짜 선 칸 (장당)" 과 룰과 같은 비율을 본다. 계산
      시간은 model.onnx 를 cv2.dnn (CPU, 메인 PC 와 같은 방식) 으로 잰다.
출력: 화면 표 + <out>/eval_<날짜시각>.md + 모델 옆 model.json (기준값 thr, 크기 배수 mult, 입력 격자 shape)
실행: python3 tools/learn/slot/seg_eval.py TAG [TAG ...]
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import glob  # 파일 찾기
import json  # 모델 옆 설정
import os  # 경로
import sys  # 인자
import time  # 계산 시간, 파일 이름

# --- 외부 라이브러리 ---------------------------------------------------------------
import cv2  # ONNX 실행 (메인 PC 와 같은 방식)
import numpy as np  # 배열
import torch  # 모델

# --- 로컬 ---------------------------------------------------------------------
from seg_data import load, real_files, to_input
from seg_model import SegNet, multiple
from synth_data import REPO, load_cfg, side_file

COLS = [
    '방식',
    '기준값',
    '시뮬 정밀',
    '시뮬 재현',
    '시뮬 F1',
    '실물 정밀',
    '실물 재현',
    '실물 가짜 선 칸/장',
    '룰과 같음',
    'ms/장',
]


def predict(model, d, mult, batch, dev):
    """Return the line probability (N, H, W) of the model on arrays d."""
    h, w = d['gray'].shape[1:]
    out = []
    with torch.no_grad():
        for k in range(0, len(d['gray']), batch):
            x = to_input(d['gray'][k : k + batch], d['hidden'][k : k + batch], mult)
            p = torch.sigmoid(model(torch.from_numpy(x).to(dev)))
            out.append(p[:, :h, :w].cpu().numpy())
    return np.concatenate(out)


def counts(pred, label, ignore):
    """Return (tp, fp, fn, false cells on label 0) of a bool prediction."""
    keep = label != ignore
    line = label == 1
    tp = int(np.sum(pred & line))
    fp = int(np.sum(pred & keep & ~line))
    return tp, fp, int(np.sum(~pred & line)), int(np.sum(pred & (label == 0)))


def score(c):
    """Return (precision, recall, F1) of counts c."""
    tp, fp, fn = c[:3]
    p, r = tp / max(tp + fp, 1), tp / max(tp + fn, 1)
    return p, r, 2 * p * r / max(p + r, 1e-9)


def row(name, thr, sim, real, n_real, agree, ms):
    """Return the text cells of one table line."""
    sp, sr, sf = score(sim)
    rp, rr, _ = score(real) if n_real else (np.nan, np.nan, 0)
    return [
        name,
        thr,
        f'{sp:.3f}',
        f'{sr:.3f}',
        f'{sf:.3f}',
        f'{rp:.3f}',
        f'{rr:.3f}',
        f'{real[3] / max(n_real, 1):.1f}',
        agree,
        ms,
    ]


def onnx_ms(path, shape, runs):
    """Return the mean cv2.dnn CPU time (ms) of one frame."""
    net = cv2.dnn.readNetFromONNX(path)
    x = np.zeros((1, *shape), np.float32)
    net.setInput(x)
    net.forward()  # 처음 한 번은 준비 시간
    t0 = time.perf_counter()
    for _ in range(runs):
        net.setInput(x)
        net.forward()
    return f'{(time.perf_counter() - t0) / runs * 1000:.1f}'


def main(tags):
    cfg = load_cfg()
    tc, ec, ignore = cfg['train'], cfg['eval'], cfg['label']['ignore']
    root, dev = (
        os.path.join(REPO, cfg['out']),
        'cuda' if torch.cuda.is_available() else 'cpu',
    )
    sim = load(sorted(glob.glob(os.path.join(root, 'synth', 'val_*.npz'))))
    real = load(real_files(root, cfg['real']['eval_days']))
    n_real = len(real.get('label', []))
    empty = (0, 0, 0, 0)
    rows = [
        row(
            '룰',
            '-',
            counts(sim['rule'], sim['label'], ignore),
            counts(real['rule'], real['label'], ignore) if n_real else empty,
            n_real,
            '1.000',
            '-',
        )
    ]
    mult = multiple(tc['widths'])
    for tag in tags:
        out = os.path.join(root, 'models', tag)
        model = SegNet(tc['widths']).to(dev).eval()
        model.load_state_dict(
            torch.load(os.path.join(out, 'best.pt'), map_location=dev)
        )
        ps = predict(model, sim, mult, tc['batch'], dev)
        cands = np.linspace(
            ec['thresholds'][0], ec['thresholds'][1], int(ec['thresholds'][2])
        )
        thr = max(cands, key=lambda t: score(counts(ps >= t, sim['label'], ignore))[2])
        rc, agree = empty, '-'
        if n_real:
            pr = predict(model, real, mult, tc['batch'], dev) >= thr
            rc = counts(pr, real['label'], ignore)
            both, either = np.sum(pr & real['rule']), np.sum(pr | real['rule'])
            agree = f'{both / max(either, 1):.3f}'
        h, w = sim['gray'].shape[1:]
        onnx, shape = os.path.join(out, 'model.onnx'), (h + -h % mult, w + -w % mult)
        with open(side_file(onnx), 'w') as f:  # 실행 (vision line_model) 이 읽는 값
            json.dump({'thr': float(thr), 'mult': mult, 'shape': shape}, f)
        ms = onnx_ms(
            onnx,
            (2, *shape),
            ec['time_runs'],
        )
        rows.append(
            row(
                tag,
                f'{thr:.2f}',
                counts(ps >= thr, sim['label'], ignore),
                rc,
                n_real,
                agree,
                ms,
            )
        )
        print(f'[eval] {tag} 끝', flush=True)
    lines = ['| ' + ' | '.join(COLS) + ' |', '|' + '---|' * len(COLS)]
    lines += ['| ' + ' | '.join(str(v) for v in r) + ' |' for r in rows]
    note = (
        f'시뮬 val {len(sim["label"])} 장, 실물 평가 {n_real} 장 '
        f'({", ".join(cfg["real"]["eval_days"])}). 실물 재현은 룰에 유리 (정답 = 룰이 본 선).'
    )
    text = '\n'.join([note, '', *lines])
    print(text)
    path = os.path.join(root, time.strftime('eval_%Y%m%d_%H%M.md'))
    with open(path, 'w') as f:
        f.write(text + '\n')
    print(f'저장: {path}')


if __name__ == '__main__':
    main(sys.argv[1:])
