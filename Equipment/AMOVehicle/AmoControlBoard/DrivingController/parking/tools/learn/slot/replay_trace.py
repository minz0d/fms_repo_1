#!/usr/bin/env python3
"""tools/learn/slot/replay_trace.py - 실물 녹화 한 개를 룰과 선 픽셀 모델로 다시 돌려 장마다 한 줄씩 냄

역할: replay_compare.py 표에서 룰과 모델의 칸이 다른 주행의 원인을 볼 때 쓴다. 같은 bag 의 탐색 구간을
      룰 / 모델로 한 번씩 다시 돌리며 (tools/real/search_eval.run, trace) 영상마다 기준 차선, 가장 가까운
      나란한 선, 칸 후보 (위치, 확인 방식), 연속 후보 수를 낸다. 그 앞 줄 [divs] 는 그 장에서 칸 조립에 쓴
      나눔 선 자리 (차선 방향 거리 mm, slot_fusion.fuse 와 같은 계산) 와 차선 방향 (deg). 끝에 결과 한 줄.
출력: 화면
실행: cd ~/pinky_learn_ws && source install/setup.bash &&
      python3 tools/learn/slot/replay_trace.py MODEL.onnx BAG [BAG ...]
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import math  # 각도
import os  # 경로
import sys  # 인자

# --- 외부 라이브러리 ---------------------------------------------------------------
from pinky_wall_parking_maneuver.lane_frame import classify, frame  # 차선 좌표, 나눔 선

# --- 로컬 ---------------------------------------------------------------------
from replay_compare import load, parser, run  # bag 읽기, 라이다 각도 기본값, 탐색
from synth_data import REPO, load_cfg  # 저장소 경로, 설정 (카메라 파일)


def divs(core, rgb, odom):
    """Print the divider positions (mm along the lane) used for this image."""
    fr = frame(core.lines, odom, core.fp)
    if fr is None:
        return print('[divs] 차선 쪽 선 없음', flush=True)
    e, n, t0, _ = fr
    per = classify(core.map.lines(sure=True), e, n, t0, core.fp)[1]
    at = sorted(round(s * 1000) for s, ta, tb in per if tb > 0.0 and ta < core.fp.width)
    print(f'[divs] {at} 차선 방향 {math.degrees(math.atan2(e[1], e[0])):+.1f} deg')


def main(model, bags):
    cam = os.path.join(REPO, load_cfg()['camera_file'])
    yaw = parser().get_default('laser_yaw')
    for bag in bags:
        ev, tfs = load(os.path.expanduser(bag).rstrip('/'))
        for name, path in (('룰', ''), ('모델', os.path.abspath(model))):
            print(f'== {os.path.basename(bag.rstrip("/"))} {name}', flush=True)
            r = run(
                ev, tfs, cam, False, yaw, trace=True, each=divs, p={'line_model': path}
            )
            print(f'== 결과 {name}: ' + ' '.join(f'{k} {v}' for k, v in r.items()))


if __name__ == '__main__':
    main(sys.argv[1], sys.argv[2:])
