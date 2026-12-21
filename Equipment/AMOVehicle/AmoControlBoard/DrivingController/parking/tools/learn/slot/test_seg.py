"""tools/learn/slot/test_seg.py - 선 픽셀 모델·자료·학습 도구 시험 (작은 가짜 자료, CPU)

실행: python3 -m pytest tools/learn/slot/test_seg.py
"""

# --- 외부 라이브러리 ---------------------------------------------------------------
import numpy as np  # 배열
import pytest  # 건너뛰기

# --- 로컬 ---------------------------------------------------------------------
import seg_data as sdt  # 시험 대상
import seg_model as sm
import seg_score as ssc
import torch  # 모델

IGNORE = 255
WIDTHS = [4, 8, 8]  # 시험용 작은 모델
SHAPE = (21, 10)  # 배수가 아닌 격자 (채움 시험)


def fake(n, rng):
    """Return a dict of KEYS arrays: one bright vertical line per frame."""
    gray = rng.integers(20, 60, (n, *SHAPE)).astype(np.uint8)
    label = np.zeros((n, *SHAPE), np.uint8)
    gray[:, :, 4], label[:, :, 4] = 230, 1
    hidden = np.zeros((n, *SHAPE), bool)
    hidden[:, :3, :] = True
    label[hidden] = IGNORE
    return {'gray': gray, 'hidden': hidden, 'label': label, 'rule': label == 1}


def test_input_padding_and_hidden():
    d = fake(2, np.random.default_rng(0))
    x = sdt.to_input(d['gray'], d['hidden'], 4)
    assert x.shape == (2, 2, 24, 12) and x.dtype == np.float32
    assert np.all(x[:, 0, :21, :10][d['hidden']] == 0) and np.all(x[:, 1, 21:] == 1)
    assert sdt.pad_to(d['label'], 4, IGNORE)[0, 22, 0] == IGNORE


def test_model_shape_and_masked_loss():
    model = sm.SegNet(WIDTHS)
    x = torch.zeros(3, 2, 24, 12)
    assert model(x).shape == (3, 24, 12) and sm.multiple(WIDTHS) == 4
    y = torch.full((1, 2, 2), IGNORE, dtype=torch.uint8)
    assert float(sm.masked_loss(torch.zeros(1, 2, 2), y, IGNORE, 10.0)) == 0.0
    y[0, 0, 0] = 1
    big = sm.masked_loss(torch.full((1, 2, 2), -5.0), y, IGNORE, 10.0)
    assert float(big) > float(
        sm.masked_loss(torch.full((1, 2, 2), 5.0), y, IGNORE, 10.0)
    )


def test_stream_mixes_real_and_pads(tmp_path):
    rng = np.random.default_rng(1)
    f = tmp_path / 'train_0000.npz'
    np.savez(f, **fake(5, rng))
    cfg = {'seed': 0, 'real_mix': 0.5, 'gain': [1.0, 1.0], 'offset': [0.0, 0.0]}
    real = fake(3, rng)
    real['gray'][:] = 7  # 실물 표시
    it = iter(sdt.TrainStream([str(f)], real, cfg, 4, IGNORE))
    xs = [next(it) for _ in range(40)]
    assert all(x.shape == (2, 24, 12) and y.shape == (24, 12) for x, y in xs)
    n_real = sum(np.isclose(x[0, 5, 5], 7 / 255) for x, _ in xs)
    assert 8 <= n_real <= 32  # 약 절반


def test_model_learns_a_line_and_scores():
    rng = np.random.default_rng(2)
    torch.manual_seed(0)
    d = fake(8, rng)
    model = sm.SegNet(WIDTHS)
    opt = torch.optim.Adam(model.parameters(), 0.02)
    x = torch.from_numpy(sdt.to_input(d['gray'], d['hidden'], 4))
    y = torch.from_numpy(sdt.pad_to(d['label'], 4, IGNORE))
    for _ in range(150):
        loss = sm.masked_loss(model(x), y, IGNORE, 5.0)
        opt.zero_grad()
        loss.backward()
        opt.step()
    p = ssc.predict(model.eval(), d, 4, 4, 'cpu') >= 0.5
    _, _, f1 = ssc.score(ssc.counts(p, d['label'], IGNORE))
    assert f1 > 0.9


def test_onnx_export_runs_in_cv2(tmp_path):
    pytest.importorskip('onnx')
    import seg_train

    path = str(tmp_path / 'm.onnx')
    seg_train.export(sm.SegNet(WIDTHS), path, (2, 24, 12), 13)
    assert float(ssc.onnx_ms(path, (2, 24, 12), 2)) >= 0.0
