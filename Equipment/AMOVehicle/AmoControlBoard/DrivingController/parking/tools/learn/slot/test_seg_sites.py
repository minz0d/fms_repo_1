"""tools/learn/slot/test_seg_sites.py - 장소별 실물 자료 나누기·학습·평가 시험 (작은 가짜 자료, CPU)

역할: 실물 주행을 장소 (bag 이름 속 글자) 와 학습 / 평가 몫으로 나누는 규칙 (seg_data.real_files), 그리고
      seg_train -> seg_eval 을 가짜 자료로 끝까지 돌려 장소별 표가 "본 장소 / 처음 보는 장소" 를 바르게
      적는지 본다. 평가 전용 주행은 어느 모델의 학습에도 들어가지 않아야 한다.
실행: python3 -m pytest tools/learn/slot/test_seg_sites.py
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import glob  # 결과 파일 찾기
import json  # 학습 기록
import os  # 경로

# --- 외부 라이브러리 ---------------------------------------------------------------
import numpy as np  # 배열
import pytest  # 건너뛰기

# --- 로컬 ---------------------------------------------------------------------
import seg_data as sdt  # 시험 대상
import seg_eval as sev
import seg_train as stn
from test_seg import WIDTHS, fake  # 가짜 장면 (밝은 세로 선)

SITES = {'main': ['_lot_', '_main_'], 'sub': ['_sub_']}
RC = {'dir': 'real_map', 'sites': SITES, 'hold': 3}
MAIN = [f'20261211_0{k}00_lot_x_{k}' for k in (1, 2, 3)]  # 메인 공간 옛 이름
MAIN += [f'20261214_0{k}00_main_x_{k}' for k in (4, 5)]  # 새 이름 (같은 장소)
RUNS = MAIN + [f'20261213_0{k}00_sub_x_{k}' for k in range(1, 6)]


def make_root(tmp_path, rng):
    """Write fake synth shards and 5 runs per site under tmp_path; return the root."""
    root = str(tmp_path)
    os.makedirs(os.path.join(root, 'synth'))
    os.makedirs(os.path.join(root, RC['dir']))
    for name in ('train_0000', 'val_0000'):
        np.savez(os.path.join(root, 'synth', name + '.npz'), **fake(8, rng))
    for run in RUNS:
        np.savez(os.path.join(root, RC['dir'], run + '.npz'), **fake(4, rng))
    np.savez(
        os.path.join(root, RC['dir'], '20261213_0900_sub_x_9.npz'), result='FIT_BAD'
    )
    return root


def names(files):
    return [os.path.basename(f)[:-4] for f in files]


def test_every_hold_th_run_of_a_site_is_eval_only(tmp_path):
    root = make_root(tmp_path, np.random.default_rng(0))
    main, sub = RUNS[:5], RUNS[5:]
    assert names(sdt.real_files(root, RC, ['main'], 'eval')) == [main[2]]
    assert names(sdt.real_files(root, RC, ['main'], 'train')) == main[:2] + main[3:]
    assert names(sdt.real_files(root, RC, ['sub'], 'eval')) == [
        sub[2]
    ]  # 정답 없는 주행 빠짐
    both = sdt.real_files(root, RC, ['main', 'sub'], 'train')
    held = sdt.real_files(root, RC, ['main', 'sub'], 'eval')
    assert len(both) == 8 and not set(both) & set(held)  # 학습과 평가가 안 겹침
    assert sdt.real_files(root, RC, [], 'train') == []  # 장소 없음 = 시뮬만


def test_train_then_eval_marks_seen_and_unseen_sites(tmp_path, monkeypatch, capsys):
    pytest.importorskip('onnx')
    root = make_root(tmp_path, np.random.default_rng(1))
    cfg = {
        'out': root,  # 절대 경로 (REPO 와 붙여도 그대로)
        'label': {'ignore': 255},
        'real': RC,
        'eval': {'thresholds': [0.3, 0.7, 3], 'time_runs': 1},
        'train': {
            'widths': WIDTHS, 'pos_weight': 5.0, 'lr': 0.02, 'weight_decay': 0.0,
            'epochs': 1, 'batch': 4, 'workers': 0, 'real_mix': 0.5, 'seed': 0,
            'log_every': 1, 'gain': [1.0, 1.0], 'offset': [0.0, 0.0], 'opset': 13,
        },
    }  # fmt: skip
    monkeypatch.setattr(stn, 'load_cfg', lambda: cfg)
    monkeypatch.setattr(sev, 'load_cfg', lambda: cfg)
    stn.main('only_main', 'main')
    stn.main('synth')
    with open(os.path.join(root, 'models', 'only_main', 'train.json')) as f:
        rec = json.load(f)
    assert (
        rec['sites'] == ['main'] and RUNS[2] not in rec['runs']
    )  # 평가 주행은 학습에 없음
    assert len(rec['runs']) == 4
    with pytest.raises(SystemExit):  # 같은 TAG 를 다른 자료로 이어 하지 못함
        stn.main('only_main', 'main,sub')
    sev.main(['only_main', 'synth'])
    text = open(glob.glob(os.path.join(root, 'eval_*.md'))[0]).read()
    main_part, sub_part = text.split('## 실물 main')[1].split('## 실물 sub')
    assert (
        '| only_main | 본 장소 |' in main_part
        and '| synth | 처음 보는 장소 |' in main_part
    )
    assert '| only_main | 처음 보는 장소 |' in sub_part and '| 룰 | - |' in sub_part
    assert f'주행: {RUNS[7]}.' in sub_part  # 평가 전용 주행 이름이 표에 적힘
