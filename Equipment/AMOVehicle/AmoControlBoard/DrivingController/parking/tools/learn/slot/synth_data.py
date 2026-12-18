#!/usr/bin/env python3
"""tools/learn/slot/synth_data.py - 칸 인식 학습 시뮬 자료: 합성 판 영상 -> 바닥 그림 + 선 정답

역할: 장면 (synth_scene) 을 참 카메라 (보정 파일 ± 오차, tools/check/synth_search.cameras) 로 그리고, 영상 효과
      (흐림, 잡음, 압축, 노출, 화면 끝 반사, 모서리 어두움) 를 넣은 뒤, 탐색과 같은 계산 (top_input.top_gray,
      LineMap 의 카메라·격자) 으로 바닥 그림을 만든다. 정답 = 같은 길로 옮긴 선 마스크 (물체·반사는 선 아님,
      화면 밖·가림 표시 칸은 정답 없음).
출력: <out>/synth/<묶음>_<번호>.npz = gray (N, H, W uint8), hidden (bool),
      label (uint8: 1 선, 0 아님, ignore), rule (bool, 같은 영상의 룰 선 칸)
이어 하기: 파일 하나 (shard 장) 가 끝날 때마다 저장. 같은 명령을 다시 실행하면 있는 파일은 건너뜀.
실행: python3 tools/learn/slot/synth_data.py [train|val] [JOBS]   (진행: 파일마다 한 줄)
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import math  # 각도
import os  # 경로
import sys  # 인자
from multiprocessing import Pool  # 동시 실행

# --- 외부 라이브러리 ---------------------------------------------------------------
import cv2  # 흐림, 압축
import numpy as np  # 배열
import yaml  # 설정

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(os.path.dirname(HERE)))
sys.path[:0] = [os.path.join(REPO, 'tools/check')] + [
    os.path.join(REPO, 'src/pinky_wall_parking_' + p)
    for p in ('maneuver', 'vision', 'perception')
]
from pinky_wall_parking_maneuver.search_params import DEFAULTS  # noqa: E402
from pinky_wall_parking_vision.line_extract import line_top  # noqa: E402
from pinky_wall_parking_vision.line_map import LineMap  # noqa: E402
from pinky_wall_parking_vision.line_model import (  # noqa: E402, F401
    LineModel,  # 학습 도구들이 여기서 가져감 (경로를 넣은 뒤라서)
    pad_to,
    side_file,
    to_input,
)
from pinky_wall_parking_vision.top_input import top_gray  # noqa: E402
from synth_scene import object_gray, sample, see_object, shade, uni  # noqa: E402
from synth_search import cameras  # noqa: E402  참 카메라, 왜곡 없는 보정 파일


def load_cfg():
    with open(os.path.join(HERE, 'config/seg.yaml')) as f:
        return yaml.safe_load(f)


def render(sc, true, pose, cfg):
    """Return (gray image float (H, W), line image bool, hidden-object image bool) of
    the scene seen by the true camera from robot pose (board frame).
    """
    ss = cfg['supersample']
    w, h = true.size
    v, u = np.mgrid[0 : h * ss, 0 : w * ss]
    g, ok = true.ground((u.ravel() + 0.5) / ss - 0.5, (v.ravel() + 0.5) / ss - 0.5)
    c, s = math.cos(pose[2]), math.sin(pose[2])
    x, y = pose[0] + c * g[:, 0] - s * g[:, 1], pose[1] + s * g[:, 0] + c * g[:, 1]
    cam = (pose[0] + c * true.pos[0], pose[1] + s * true.pos[0], true.pos[2])
    gray, line = shade(sc, x, y)
    idx, hx, hy = see_object(sc, cam, x, y)
    obj = object_gray(sc, idx, hx, hy)
    gray, line = np.where(idx >= 0, obj, gray), line & (idx < 0) & ok
    gray = np.where(ok, gray, sc.outside or sc.floor)  # 바닥을 안 보는 픽셀 (지평선 위)
    hid = np.isin(idx, [k for k, o in enumerate(sc.objects) if o['hidden']])

    def mean(a):  # 나눠 그린 픽셀을 한 픽셀로
        return a.astype(float).reshape(h, ss, w, ss).mean(axis=(1, 3))

    return mean(gray), mean(line) >= cfg['line_cover'], mean(hid) > 0


def effects(img, cfg, rng):
    """Return the uint8 gray image after exposure, vignette, edge glare, blur, noise
    and JPEG (cfg = synth image).
    """
    h, w = img.shape
    v, u = np.mgrid[0:h, 0:w]
    r2 = ((u - w / 2) / (w / 2)) ** 2 + ((v - h / 2) / (h / 2)) ** 2
    img = img * uni(rng, cfg['gain']) * (1.0 - uni(rng, cfg['vignette']) * r2 / 2)
    if rng.random() < cfg['glare_p']:
        band, gain = uni(rng, cfg['glare_px']), uni(rng, cfg['glare_gain'])
        edge = u if rng.integers(2) else w - 1 - u  # 왼쪽 / 오른쪽 끝
        img = img + gain * np.clip(1.0 - edge / band, 0.0, 1.0)
    sd = uni(rng, cfg['blur'])
    if sd > 0:
        img = cv2.GaussianBlur(img, (0, 0), sd)
    img = img + rng.normal(0.0, uni(rng, cfg['noise_sd']), img.shape)
    img = np.clip(img, 0, 255).astype(np.uint8)
    q = int(uni(rng, cfg['jpeg']))
    return cv2.imdecode(cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, q])[1], 0)


def one(rng, cfg, ignore):
    """Return (gray top view, hidden cells, label cells, rule line cells) of one random
    sample.
    """
    sy, err = cfg['synth'], cfg['synth']['cam_err']
    d = {
        k: rng.uniform(-err[n], err[n])
        for k, n in (('dt', 'tilt'), ('dr', 'roll'), ('dz', 'z'), ('dyaw', 'yaw'))
    }
    true, path = cameras(**d)
    lm = LineMap.with_camera(path, DEFAULTS['confirm_tol'])  # 탐색과 같은 카메라·격자
    os.unlink(path)
    sc, po = sample(rng, sy), sy['pose']
    pose = (
        uni(rng, po['ahead']),
        uni(rng, po['lane_off']),
        math.radians(uni(rng, po['yaw'])),
    )
    img, line, hid = render(sc, true, pose, sy)
    rgb = np.repeat(effects(img, sy['image'], rng)[:, :, None], 3, axis=2)
    occ = hid.astype(np.uint8) * 255
    gray, seen, cars = top_gray(rgb, occ, lm.cam, lm.lp)
    truth, _, _ = top_gray(
        np.repeat((line * 255).astype(np.uint8)[:, :, None], 3, 2), occ, lm.cam, lm.lp
    )
    hidden = cars | ~seen
    rule = line_top(rgb, occ, lm.cam, lm.lp, lm.xp) > 0  # 같은 영상의 룰 결과 (비교용)
    return gray, hidden, np.where(hidden, ignore, truth > 0).astype(np.uint8), rule


def shard(job):
    """Write one shard file (skip if it exists); return a progress line."""
    split, k = job
    cfg = load_cfg()
    out = os.path.join(REPO, cfg['out'], 'synth', f'{split}_{k:04d}.npz')
    if os.path.exists(out):
        return f'{os.path.basename(out)}: 이미 있음, 건너뜀'
    rng = np.random.default_rng(cfg['synth']['seed'][split] + k)
    rows = [one(rng, cfg, cfg['label']['ignore']) for _ in range(cfg['synth']['shard'])]
    os.makedirs(os.path.dirname(out), exist_ok=True)
    keys = ('gray', 'hidden', 'label', 'rule')
    np.savez_compressed(
        out + '.tmp.npz',
        **{k: np.stack(v) for k, v in zip(keys, zip(*rows, strict=True), strict=True)},
    )
    os.replace(out + '.tmp.npz', out)  # 다 쓴 뒤 이름 바꿈 (멈춰도 반쪽 파일 없음)
    ratio = np.mean([np.mean(r[2] == 1) for r in rows])
    return f'{os.path.basename(out)}: {len(rows)} 장, 선 칸 비율 {ratio:.4f}'


def main(split='train', jobs='4'):
    cfg = load_cfg()
    n = cfg['synth']['shards'][split]
    print(
        f'시뮬 자료 {split}: 파일 {n} 개 x {cfg["synth"]["shard"]} 장, 동시 {jobs}',
        flush=True,
    )
    with Pool(int(jobs)) as pool:
        for i, msg in enumerate(
            pool.imap_unordered(shard, [(split, k) for k in range(n)]), 1
        ):
            print(f'[{i}/{n}] {msg}', flush=True)


if __name__ == '__main__':
    main(*sys.argv[1:])
