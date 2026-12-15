"""tools/learn/slot/seg_score.py - 선 픽셀 모델 점수 계산 (칸 단위)

역할: 모델 예측 (predict), 정답과 견준 칸 수 (counts), 정밀·재현·F1 (score), cv2.dnn 계산 시간 (onnx_ms).
      seg_eval 의 시뮬 표와 장소별 실물 표가 같은 계산을 쓴다 (파일 200 줄 규칙으로 seg_eval 에서 나눔).
실행: 라이브러리 (seg_eval.py, test_seg.py)
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import time  # 계산 시간

# --- 외부 라이브러리 ---------------------------------------------------------------
import cv2  # ONNX 실행 (메인 PC 와 같은 방식)
import numpy as np  # 배열
import torch  # 모델

# --- 로컬 ---------------------------------------------------------------------
from seg_data import to_input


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


def cells(c, n=None):
    """Return the table cells of counts c: precision, recall, F1 (+ false line cells
    per frame when the frame count n is given).
    """
    out = [f'{v:.3f}' for v in score(c)]
    return out if n is None else out + [f'{c[3] / max(n, 1):.1f}']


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
