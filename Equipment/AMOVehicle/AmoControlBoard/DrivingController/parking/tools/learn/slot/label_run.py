"""tools/learn/slot/label_run.py - 실물 정답 도구 공용: 녹화 재생과 bag 묶음 반복

역할: label_real.py (룰 선 정답) 과 label_map.py (도면 정답) 가 같이 쓰는 두 부분을 한 곳에 둔다.
      replay = bag 하나의 탐색 구간을 룰로 다시 돌려 (search_eval.run) 영상마다 odom·지도 자세·바닥 그림·
      가림·룰 선을 모음. run_bags = bag 마다 정답 함수를 부르고 <out>/<폴더>/<bag>.npz 로 저장 (이어 하기:
      있는 파일은 건너뜀, 다 쓴 뒤 이름 바꿈), 진행 한 줄씩.
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import os  # 경로
import sys  # 경로 넣기

# --- 외부 라이브러리 ---------------------------------------------------------------
import numpy as np  # 저장

# --- 로컬 ---------------------------------------------------------------------
from synth_data import REPO  # 저장소 경로 (src 경로도 넣음)

sys.path.insert(0, os.path.join(REPO, 'tools/real'))
from bag_decode import load  # noqa: E402  bag 읽기
from label_core import frame_input  # noqa: E402  바닥 그림·가림·룰 선
from pinky_wall_parking_vision.map_math import compose  # noqa: E402
from search_eval import run  # noqa: E402  탐색 다시 돌리기
from search_eval_args import parser  # noqa: E402  라이다 장착 각도 기본값


def replay(bag, cfg):
    """Return (bag events, search result, core, frames [(odom, map pose, gray, hidden,
    rule)]) of one bag; core is None when the bag has no search.
    """
    ev, tfs = load(bag)
    if not any(s == 'CRUISE' for _, s in ev['search']):
        return ev, {'result': 'NO_SEARCH'}, None, []
    seen, box = [], {}

    def each(core, rgb, odom):
        box['core'] = core
        pose = compose(core.map.corr, odom)
        seen.append((odom, pose, *frame_input(core.map, rgb, core.boxes)))

    cam = os.path.join(REPO, cfg['camera_file'])
    res = run(ev, tfs, cam, False, parser().get_default('laser_yaw'), each=each)
    return ev, res, box.get('core'), seen


def run_bags(bags, out_dir, label_bag):
    """Call label_bag(bag) -> (text, dict of arrays) for every bag and save
    out_dir/<bag>.npz (result = text); bags already done are skipped.
    """
    os.makedirs(out_dir, exist_ok=True)
    for i, bag in enumerate(bags, 1):
        bag = os.path.expanduser(bag).rstrip('/')
        path = os.path.join(out_dir, os.path.basename(bag) + '.npz')
        head = f'[{i}/{len(bags)}] {os.path.basename(bag)}:'
        if os.path.exists(path):
            print(head, '이미 있음, 건너뜀', flush=True)
            continue
        try:
            result, d = label_bag(bag)
        except SystemExit as e:  # 읽을 수 없는 bag (odom 없음 등): 적고 다음으로
            result, d = f'SKIP ({e})', {}
        np.savez_compressed(path + '.tmp.npz', result=result, **d)
        os.replace(path + '.tmp.npz', path)  # 다 쓴 뒤 바꿈 (멈춰도 반쪽 파일 없음)
        print(head, f'{result},', f'영상 {len(d.get("label", []))} 장', flush=True)
