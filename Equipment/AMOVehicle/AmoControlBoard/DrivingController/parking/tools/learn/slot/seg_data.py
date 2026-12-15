"""tools/learn/slot/seg_data.py - 학습·평가 자료 읽기 (시뮬 파일 + 실물 주행)

역할: 실물 주행 파일 (도면 정답) 을 장소와 학습 / 평가 몫으로 나누고 (real_files) 묶어 읽고 (load), 학습
      표본을 끝없이 낸다 (TrainStream: 시뮬 파일 순서를 섞어 한 파일씩 읽음 = 메모리 적게, 실물은 real_mix
      비율로 섞음, 밝기 증강). 모델 입력 만들기 (to_input) 는 vision line_model 것을 씀 = 실행과 같은 입력.
      나누기: 장소 = bag 이름 속 글자들 (config real.sites), 장소마다 이름 순서로 hold 번째 주행마다 평가
      전용 (어느 모델도 학습에 안 씀) -> "본 장소의 처음 보는 주행" 과 "처음 보는 장소" 를 같은 주행으로 잼.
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


def real_files(root, rc, sites, part):
    """Return the labelled real run files of the sites (names in rc['sites']) for
    part 'train' or 'eval': per site, every rc['hold']-th run by name is eval only.
    Runs without a label (the map fit failed) are left out before the split.
    """
    out = []
    for site in sites:
        runs = [
            f
            for f in sorted(glob.glob(os.path.join(root, rc['dir'], '*.npz')))
            if any(m in os.path.basename(f) for m in rc['sites'][site])
            and 'label' in np.load(f)
        ]
        held = runs[rc['hold'] - 1 :: rc['hold']]
        out += held if part == 'eval' else [f for f in runs if f not in held]
    return out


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
