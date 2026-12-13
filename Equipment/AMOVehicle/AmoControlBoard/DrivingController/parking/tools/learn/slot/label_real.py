#!/usr/bin/env python3
"""tools/learn/slot/label_real.py - 실물 녹화 (bag) 에 선 정답을 입혀 학습 자료로 저장

역할: bag 마다 탐색 구간을 룰로 다시 돌리고 (tools/real/search_eval.run = 탐색 노드와 같은 계산), 칸 후보가
      나온 주행이면 (확정 = DONE, 확정 전에 끝남 = NONE / FAIL) 그 후보들의 평균 칸과 그 주행에서 모아 맞춘
      선으로 영상마다 정답을 만든다 (label_core). 후보가 없는 주행·읽을 수 없는 bag 은 결과만 남긴다.
출력: <out>/real/<bag 이름>.npz = gray (N, H, W uint8), hidden (bool), rule (bool, 룰 선 칸),
      label (uint8: 1 선, 0 아님, ignore), result
이어 하기: bag 하나가 끝날 때마다 저장. 같은 명령을 다시 실행하면 있는 파일은 건너뜀.
실행: cd ~/pinky_learn_ws && source install/setup.bash &&
      python3 tools/learn/slot/label_real.py ~/real_bags/2026*   (진행: bag 마다 한 줄)
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import os  # 경로
import sys  # 인자

# --- 외부 라이브러리 ---------------------------------------------------------------
import numpy as np  # 배열

# --- 로컬 ---------------------------------------------------------------------
from synth_data import REPO, load_cfg  # 저장소 경로 (src 경로도 넣음), 설정

# isort: split
from label_core import class_map, frame_label, structure  # noqa: E402  룰 선 정답
from label_run import replay, run_bags  # noqa: E402  녹화 재생, bag 묶음 반복


def label_bag(bag, cfg):
    """Return (result text, dict of stacks gray / hidden / rule / label) of one bag."""
    _, res, core, seen = replay(bag, cfg)
    if core is None or not core.hits:  # 칸 후보가 한 번도 없음 = 정답을 만들 기준 없음
        return f'{res["result"]} 후보 0', {}
    lab = cfg['label']
    slot, size, _ = core.goal()
    lines = structure(core.map.lines(), slot, size, lab)
    classes = class_map(core.map, lines, slot, size, lab)
    out = {'gray': [], 'hidden': [], 'rule': [], 'label': []}
    for _, pose, gray, hidden, rule in seen:
        label = frame_label(core.map, classes, pose, hidden, rule, lab['ignore'])
        for k, v in zip(out, (gray, hidden, rule, label), strict=True):
            out[k].append(v)
    y, r = np.array(out['label']), np.array(out['rule'])
    return (
        f'{res["result"]} 후보 {len(core.hits)} 선 {len(lines)} 개, 선 칸 비율 '
        f'{np.mean(y == 1):.4f}, 선 없는 곳의 룰 가짜 선 칸 {int(np.sum(r & (y == 0)))}',
        out,
    )


def main(bags):
    cfg = load_cfg()
    out = os.path.join(REPO, cfg['out'], 'real')
    run_bags(bags, out, lambda bag: label_bag(bag, cfg))


if __name__ == '__main__':
    main(sys.argv[1:])
