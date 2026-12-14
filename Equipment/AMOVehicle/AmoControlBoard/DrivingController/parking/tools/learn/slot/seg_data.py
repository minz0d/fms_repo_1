"""tools/learn/slot/seg_data.py - 학습·평가 자료 읽기 (시뮬 파일 + 실물 주행)

역할: 실물 주행 파일을 날짜로 나누고 (real_files) 묶어 읽고 (load), 학습 표본을 끝없이 낸다 (TrainStream:
      시뮬 파일 순서를 섞어 한 파일씩 읽음 = 메모리 적게, 실물은 real_mix 비율로 섞음, 밝기 증강). 모델 입력
      만들기 (to_input) 는 vision line_model 것을 씀 = 실행과 같은 입력.
실행: 라이브러리 (seg_train.py, seg_eval.py, test_seg.py)
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import glob  # 파일 찾기
import os  # 경로

# --- 외부 라이브러리 ---------------------------------------------------------------
import numpy as np  # 배열

# --- 로컬 ---------------------------------------------------------------------
from synth_data import pad_to, to_input  # vision line_model 것 (실행과 같은 입력)
from torch.utils.data import IterableDataset, get_worker_info  # 자료 흐름

KEYS = ('gray', 'hidden', 'label', 'rule')  # 자료 파일 안 배열


def real_files(root, days, frac=1.0, seed=0):
    """Return labelled real run files of the given days (bag name prefixes); frac < 1
    keeps that share of runs (random, fixed seed).
    """
    out = []
    for f in sorted(glob.glob(os.path.join(root, 'real', '*.npz'))):
        if os.path.basename(f)[:8] in days and 'label' in np.load(f):
            out.append(f)
    n = int(np.ceil(frac * len(out)))
    return sorted(np.random.default_rng(seed).permutation(out)[:n].tolist())


def load(files):
    """Return a dict of the KEYS arrays of the files stacked along frames."""
    parts = [np.load(f) for f in files]
    return {k: np.concatenate([p[k] for p in parts]) for k in KEYS} if parts else {}


class TrainStream(IterableDataset):
    """Endless training samples (x, label): synth shards + real frames."""

    def __init__(self, shards, real, cfg, mult, ignore):
        self.shards, self.real, self.cfg = shards, real, cfg
        self.mult, self.ignore = mult, ignore

    def sample(self, d, k, rng):
        """Return (x, label) of frame k of arrays d, with brightness augmentation."""
        c = self.cfg
        g = d['gray'][k] * rng.uniform(*c['gain']) + rng.uniform(*c['offset'])
        x = to_input(np.clip(g, 0, 255), d['hidden'][k], self.mult)
        return x, pad_to(d['label'][k], self.mult, self.ignore)

    def __iter__(self):
        info = get_worker_info()
        wid, nw = (info.id, info.num_workers) if info else (0, 1)
        rng = np.random.default_rng([self.cfg['seed'], wid, os.getpid()])
        n_real = len(self.real.get('label', []))
        odds = self.cfg['real_mix'] / (1.0 - self.cfg['real_mix']) if n_real else 0.0
        while True:
            for f in rng.permutation(self.shards)[wid::nw]:
                d = np.load(f)
                d = {k: d[k] for k in ('gray', 'hidden', 'label')}
                for k in rng.permutation(len(d['label'])):
                    if rng.random() < odds:
                        yield self.sample(self.real, rng.integers(n_real), rng)
                    yield self.sample(d, k, rng)
