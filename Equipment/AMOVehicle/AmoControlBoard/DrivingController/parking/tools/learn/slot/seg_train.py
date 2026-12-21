#!/usr/bin/env python3
"""tools/learn/slot/seg_train.py - 선 픽셀 구분 모델 학습 (WSL GPU, 이어 하기)

역할: 시뮬 학습 파일 + 고른 장소의 실물 학습 주행 (config real: 도면 정답, 평가 전용 주행 제외) 으로 SegNet 을
      학습한다. 한 바퀴 (시뮬 학습 자료 한 번) 마다 시뮬 val 손실을 재고 저장. 가장 좋은 바퀴를 best.pt,
      끝나면 model.onnx (메인 PC 에서 cv2.dnn 으로 읽음) 로 낸다.
출력: <out>/models/<TAG>/ckpt.pt (이어 하기), best.pt, model.onnx, log.txt,
      train.json (학습에 쓴 장소·주행 = seg_eval 이 "본 장소 / 처음 보는 장소" 를 가르는 근거)
이어 하기: 같은 명령을 다시 실행하면 ckpt.pt 의 다음 바퀴부터.
실행: python3 tools/learn/slot/seg_train.py TAG [장소,장소]
      (예: map_main main / map_sub sub / map_both main,sub / 장소 없이 = 시뮬만)
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import glob  # 파일 찾기
import json  # 학습에 쓴 장소 기록
import os  # 경로
import sys  # 인자
import time  # 걸린 시간

# --- 외부 라이브러리 ---------------------------------------------------------------
import numpy as np  # 배열
import torch  # 학습

# --- 로컬 ---------------------------------------------------------------------
from seg_data import TrainStream, load, pad_to, real_files, to_input
from seg_model import SegNet, masked_loss, multiple
from synth_data import REPO, load_cfg
from torch.utils.data import DataLoader  # 묶음


def val_loss(model, files, tc, mult, ignore, dev):
    """Return the mean masked loss of the model over synth val files."""
    model.eval()
    total, n = 0.0, 0
    with torch.no_grad():
        for f in files:
            d = np.load(f)
            for k in range(0, len(d['label']), tc['batch']):
                s = slice(k, k + tc['batch'])
                x = torch.from_numpy(to_input(d['gray'][s], d['hidden'][s], mult))
                y = torch.from_numpy(pad_to(d['label'][s], mult, ignore))
                out = model(x.to(dev))
                total += float(masked_loss(out, y.to(dev), ignore, tc['pos_weight']))
                n += 1
    model.train()
    return total / max(n, 1)


def save(obj, path):
    """Save obj to path through a temporary file (no half file on stop)."""
    torch.save(obj, path + '.tmp')
    os.replace(path + '.tmp', path)


def export(model, path, shape, opset):
    """Write the model as ONNX (fixed input shape, legacy exporter for cv2.dnn)."""
    model.cpu().eval()
    x = torch.zeros(1, *shape)
    torch.onnx.export(model, x, path, dynamo=False, opset_version=opset)


def main(tag, sites=''):
    cfg = load_cfg()
    tc, ignore = cfg['train'], cfg['label']['ignore']
    root = os.path.join(REPO, cfg['out'])
    out = os.path.join(root, 'models', tag)
    os.makedirs(out, exist_ok=True)
    mult, dev = multiple(tc['widths']), 'cuda' if torch.cuda.is_available() else 'cpu'
    synth = sorted(glob.glob(os.path.join(root, 'synth', 'train_*.npz')))
    val = sorted(glob.glob(os.path.join(root, 'synth', 'val_*.npz')))
    sites = [s for s in sites.split(',') if s]  # 빈 값 = 시뮬만
    runs = real_files(root, cfg['real'], sites, 'train')
    rec = {'sites': sites, 'runs': [os.path.basename(r) for r in runs]}
    note = os.path.join(out, 'train.json')
    if os.path.exists(
        note
    ):  # 이어 하기: 같은 자료로만 (다른 자료면 표의 장소 표시가 틀려짐)
        with open(note) as f:
            if json.load(f) != rec:
                raise SystemExit(
                    f'[{tag}] 이미 다른 자료로 학습한 TAG: {note} (새 TAG 를 쓰세요)'
                )
    with open(note, 'w') as f:
        json.dump(rec, f)
    model = SegNet(tc['widths']).to(dev)
    opt = torch.optim.AdamW(
        model.parameters(), tc['lr'], weight_decay=tc['weight_decay']
    )
    state = {'epoch': 0, 'best': float('inf')}
    ckpt = os.path.join(out, 'ckpt.pt')
    if os.path.exists(ckpt):
        c = torch.load(ckpt, map_location=dev)
        model.load_state_dict(c['model'])
        opt.load_state_dict(c['opt'])
        state = c['state']
    print(
        f'[{tag}] 시뮬 {len(synth)} 파일, 실물 {sites or "없음"} {len(runs)} 주행, 장치 {dev}, '
        f'바퀴 {state["epoch"]}/{tc["epochs"]} 부터',
        flush=True,
    )
    stream = TrainStream(synth, load(runs), tc, mult, ignore)
    loader = iter(DataLoader(stream, tc['batch'], num_workers=tc['workers']))
    steps = sum(len(np.load(f)['label']) for f in synth) // tc['batch']
    for ep in range(state['epoch'], tc['epochs']):
        t0, run = time.time(), 0.0
        for s in range(1, steps + 1):
            x, y = next(loader)
            loss = masked_loss(model(x.to(dev)), y.to(dev), ignore, tc['pos_weight'])
            opt.zero_grad()
            loss.backward()
            opt.step()
            run += float(loss)
            if s % tc['log_every'] == 0:
                print(
                    f'[{tag}] 바퀴 {ep + 1} 걸음 {s}/{steps} 손실 '
                    f'{run / tc["log_every"]:.4f}',
                    flush=True,
                )
                run = 0.0
        v = val_loss(model, val, tc, mult, ignore, dev)
        state = {'epoch': ep + 1, 'best': min(state['best'], v)}
        if v <= state['best']:
            save(model.state_dict(), os.path.join(out, 'best.pt'))
        save(
            {'model': model.state_dict(), 'opt': opt.state_dict(), 'state': state}, ckpt
        )
        line = f'[{tag}] 바퀴 {ep + 1} 끝: 시뮬 val 손실 {v:.4f} ({time.time() - t0:.0f} s)'
        print(line, flush=True)
        with open(os.path.join(out, 'log.txt'), 'a') as f:
            f.write(line + '\n')
    model.load_state_dict(torch.load(os.path.join(out, 'best.pt'), map_location=dev))
    h, w = np.load(val[0])['gray'].shape[1:]
    export(
        model,
        os.path.join(out, 'model.onnx'),
        (2, h + -h % mult, w + -w % mult),
        tc['opset'],
    )
    print(f'[{tag}] 저장: {out}/model.onnx', flush=True)


if __name__ == '__main__':
    main(*sys.argv[1:])
