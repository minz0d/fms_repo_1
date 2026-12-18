#!/usr/bin/env python3
"""tools/learn/slot/overlay.py - 실물 정답을 바닥 그림에 겹쳐 한 장으로 모음 (눈으로 확인용)

역할: label_real.py 가 만든 자료에서 고르게 뽑은 장마다, 위에서 본 바닥 그림 (위 = 로봇 앞, 왼쪽 = 로봇 왼쪽) 과
      그 위에 정답을 겹친 그림 (선 = 색, 정답 없음 = 어둡게) 을 위아래로 붙여 한 장에 모은다.
출력: <out>/overlay_<폴더>.png (폴더 = real (label_real, 기본) / real_map (label_map))
실행: python3 tools/learn/slot/overlay.py [폴더]
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import glob  # 자료 파일 찾기
import os  # 경로
import sys  # 인자

# --- 외부 라이브러리 ---------------------------------------------------------------
import cv2  # 그림 저장
import numpy as np  # 배열

# --- 로컬 ---------------------------------------------------------------------
from synth_data import REPO, LineMap, load_cfg  # 저장소 경로 (src 경로도 넣음), 설정


def tile(gray, label, cfg, ignore, rows, dark=None):
    """Return the BGR tile of one frame: plain view above, label overlay below (dark =
    line cells taken out as hidden, drawn in dark_bgr).
    """

    def up(a):  # 격자 (행 = 오른쪽 -> 왼쪽, 열 = 앞) -> 그림 (위 = 앞, 왼쪽 = 왼쪽)
        return a[rows].T[::-1, ::-1]

    plain = cv2.cvtColor(up(gray), cv2.COLOR_GRAY2BGR)
    over = plain.copy()
    over[up(label) == ignore] = over[up(label) == ignore] * cfg['ignore_gain']
    over[up(label) == 1] = cfg['line_bgr']
    if dark is not None:
        over[up(dark)] = cfg['dark_bgr']
    both = np.vstack([plain, over])
    return cv2.resize(
        both, None, fx=cfg['scale'], fy=cfg['scale'], interpolation=cv2.INTER_NEAREST
    )


def main(sub='real'):
    cfg = load_cfg()
    ov, ignore = cfg['overlay'], cfg['label']['ignore']
    files = sorted(glob.glob(os.path.join(REPO, cfg['out'], sub, '*.npz')))
    frames = []  # (파일, 장 번호)
    for f in files:
        z = np.load(f)
        frames += [(f, k) for k in range(len(z['label']))] if 'label' in z else []
    if not frames:
        raise SystemExit(
            f'정답이 있는 자료 없음 ({sub}): label_real.py / label_map.py 를 먼저 실행'
        )
    pick = [frames[int(i)] for i in np.linspace(0, len(frames) - 1, ov['count'])]
    lp, tiles = LineMap().lp, []  # 격자 크기 (탐색과 같은 값)
    mid, half = int(lp.side / lp.res), int(ov['crop_y'] / lp.res)
    for f, k in pick:
        d = np.load(f)
        tiles.append(
            tile(
                d['gray'][k],
                d['label'][k],
                ov,
                ignore,
                slice(mid - half, mid + half),
                d['dark'][k] if 'dark' in d else None,
            )
        )
        name, tx = os.path.basename(f)[:-4], ov['text']
        cv2.putText(
            tiles[-1], name, tx['at'], cv2.FONT_HERSHEY_SIMPLEX, tx['scale'], tx['bgr']
        )
        print(f'{len(tiles)}/{len(pick)} {name} {k} 번째 장', flush=True)
    tiles += [np.zeros_like(tiles[0])] * (-len(tiles) % ov['cols'])  # 마지막 줄 채움
    grid = [
        np.hstack(tiles[i : i + ov['cols']]) for i in range(0, len(tiles), ov['cols'])
    ]
    out = os.path.join(REPO, cfg['out'], f'overlay_{sub}.png')
    cv2.imwrite(out, np.vstack(grid))
    print(f'저장: {out}')


if __name__ == '__main__':
    main(*sys.argv[1:2])
