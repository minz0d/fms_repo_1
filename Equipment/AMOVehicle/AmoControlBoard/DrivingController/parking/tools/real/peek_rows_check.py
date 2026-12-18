#!/usr/bin/env python3
"""tools/real/peek_rows_check.py

실물 엿보기 회차 (arrows:=free peek:=true) 의 바닥 선을 영상마다 다시 풀어 줄 판단을 봄 (읽기만)

역할: 줄을 못 찾았을 때 선이 안 보였는지, 판단이 갈렸는지, 확정 수 (6 장, 5 mm) 에 못 미쳤는지 가린다.
방법: bag 의 /lot_arrow/lines (odom 선 + 찍힌 자세) 와 /lot_drive/debug (지도 자세 기록) 를 읽음.
      - odom -> 지도 = lot_base.to_map: 출발 기록 (free_start, 없으면 첫 기록) + 그 전 선 기록 odom
      - 차로 선 = 지도 차로 가운데 (ENTER y 1.135, TO_EXIT y 0.37) 근사, --arrows = 본 화살표 선 (노드)
      - 영상마다 그 차로의 쪽별 free_rows.row_marks 판단, 그쪽 선 수 (offset 밖), 직각 가까운 끝들
      - 끝에 쪽별 판단 모음 + 노드와 같은 확정 규칙 (row_found 처음 확정, row_fix 평행 바로잡기) 결과
      - --replay: 기록된 선 대신 같은 영상 (/camera/image_raw/compressed, 선 기록과 찍힌 시각 같은 장) 을 지금
        코드의 ArrowEye.look 로 다시 풀어 봄 (고친 선 자르기 확인용). 라이다 물체 가림은 안 함 (노드와 다름).
        --polarity bright: 밝은 띠 (흰 선) 만 선으로 봄. --save 폴더: 판단이 난 장마다 영상에 본 선
        (보라) 과 끝 (초록 = 진짜 끝, 빨강 = 잘린 끝) 을 그려 저장 (--all 이면 모든 장)
실행: cd ~/pinky_arrow_check && source install/setup.bash &&
      PYTHONNOUSERSITE=1 python3 tools/real/peek_rows_check.py ~/bags/<녹화> [--arrows]
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import argparse  # 인자
import glob  # mcap 파일
import json  # 기록 풀기
import math  # 각도
import os  # 경로
import sys  # 같은 폴더 도구 경로
from dataclasses import replace  # 선 뽑기 값 바꾸기

# --- 외부 라이브러리 ---------------------------------------------------------------
import numpy as np  # 벡터

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from bag_msgs import dec_image, dec_string  # noqa: E402
from bag_read import read_mcap  # noqa: E402
from peek_lanes import arrow_lanes  # noqa: E402
from pinky_wall_parking_maneuver.free_rows import (  # noqa: E402
    row_fix,
    row_found,
    row_marks,
)
from pinky_wall_parking_maneuver.obstacles import ObsParams  # noqa: E402
from pinky_wall_parking_maneuver.pose_math import compose, relative  # noqa: E402

LANES = {'ENTER': ((0.0, 1.135), (-1.0, 0.0)), 'TO_EXIT': ((0.0, 0.37), (1.0, 0.0))}
OFFSET, GATE, TOL, K = 0.07, math.radians(45.0), 0.005, 6  # 노드 값 (lot_real 실물)
DEPTH = ObsParams().body_x[1] - ObsParams().body_x[0]  # 가장 얕은 칸 (바로잡기 = 그 반)
NAMES = {1: 'left', -1: 'right'}
CAM = 'src/pinky_wall_parking_vision/config/camera_pinky1.yaml'  # robot pinky1 카메라


def records(bag, topic):
    return [
        json.loads(dec_string(d))
        for f in sorted(glob.glob(os.path.join(bag, '*.mcap')))
        for _, _, d in read_mcap(f, {topic})
    ]


def states(debug):
    """Return [(t, state)] of the drive records (state in force from t)."""
    return [(r['t'], r.get('state')) for r in debug if 't' in r]


def state_at(rows, t):
    s = None
    for tt, st in rows:
        if tt > t:
            break
        s = st
    return s


def side_info(segs, p, u, side):
    """Return (lines beyond offset on that side, true near ends of perpendicular
    ones; a cut end shows as 'cut').
    """
    left, n, ends = np.array([-u[1], u[0]]), 0, []
    for a, b, real in segs:
        a, b = np.asarray(a) - p, np.asarray(b) - p
        sa, sb = side * float(a @ left), side * float(b @ left)
        if min(sa, sb) <= OFFSET:
            continue
        n += 1
        d = b - a
        if abs(float(d @ u)) < math.cos(GATE) * float(np.linalg.norm(d)):
            ends.append(round(min(sa, sb), 3) if real[sa > sb] else 'cut')
    return n, sorted(ends, key=str)


def replayed(bag, lines, cam_file, polarity):
    """Return the line records rebuilt from the same images with the code now."""
    import cv2  # 영상 풀기 (--replay 때만)
    from pinky_wall_parking_maneuver.pose_math import compose as comp
    from pinky_wall_parking_vision.arrow_find import ArrowEye

    eye, want = ArrowEye(cam_file, 0.005), {round(r['t'], 3): r for r in lines}
    if polarity:
        eye.xp = replace(eye.xp, polarity=polarity)  # 선 밝기 (auto / bright / dark)
    out = []
    for f in sorted(glob.glob(os.path.join(bag, '*.mcap'))):
        for _, _, d in read_mcap(f, {'/camera/image_raw/compressed'}):
            st, jpg = dec_image(d)
            r = want.get(round(st, 3))
            if r is None:
                continue
            bgr = cv2.imdecode(np.frombuffer(jpg, np.uint8), cv2.IMREAD_COLOR)
            if bgr is None:
                continue
            robot, rgb = tuple(r['robot']), cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
            segs, seen = [], eye.look(rgb)[1]
            for a, b, real in seen:
                q = [comp(robot, (*p, 0.0))[:2] for p in (a, b)]
                segs.append([*q[0], *q[1], *[int(e) for e in real]])
            out.append({**r, 'lines': segs, 'jpg': jpg, 'seen': seen})
    print(f'[peek] 다시 푼 영상 {len(out)} / {len(lines)} 장 (지금 코드, 가림 없음)')
    return sorted(out, key=lambda r: r['t']), eye


def save_frame(path, r, eye, text):
    """Save the image of record r with its floor lines drawn (green = true end,
    red = cut end).
    """
    import cv2  # 그리기 (--save 때만)

    img = cv2.imdecode(np.frombuffer(r['jpg'], np.uint8), cv2.IMREAD_COLOR)
    for a, b, real in r['seen']:
        px, ok = eye.cam.pixel(np.array([a, b]))
        if not ok.all():
            continue
        pa, pb = (tuple(int(v) for v in q) for q in px)
        cv2.line(img, pa, pb, (255, 0, 255), 2)
        for q, e in ((pa, real[0]), (pb, real[1])):
            cv2.circle(img, q, 5, (0, 200, 0) if e else (0, 0, 255), -1)
    cv2.putText(img, text, (5, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 255, 255), 1)
    cv2.imwrite(path, img)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('bag')
    ap.add_argument('--all', action='store_true', help='판단 없는 장도 출력')
    ap.add_argument('--replay', action='store_true', help='영상을 지금 코드로 다시 풂')
    ap.add_argument('--camera', default=CAM, help='카메라 파일 (--replay)')
    ap.add_argument('--save', default='', help='판단 난 장 그림 폴더 (--replay)')
    ap.add_argument('--polarity', default='', help='선 밝기 바꿔 보기 (--replay)')
    ap.add_argument('--arrows', action='store_true', help='차로 선 = 본 화살표 (노드)')
    a = ap.parse_args()
    debug = records(a.bag, '/lot_drive/debug')
    lines, eye = records(a.bag, '/lot_arrow/lines'), None
    if a.replay:
        lines, eye = replayed(a.bag, lines, a.camera, a.polarity)
    os.makedirs(a.save, exist_ok=True) if a.save else None
    first = next((r for r in debug if r.get('event') == 'free_start'), debug[0])
    start = tuple(first['pose'])
    before = [r for r in lines if r['t'] <= first['t']] or lines[:1]
    odom0 = tuple(before[-1]['robot'])
    rows, lanes = states(debug), arrow_lanes(debug, LANES) if a.arrows else LANES
    print(f'[peek] 선 기록 {len(lines)} 장, 출발 {start}, odom0 {odom0}')
    marks = {}
    for r in lines:
        st = state_at(rows, r['t'])
        if st not in lanes:
            continue
        p, u = (np.asarray(v, float) for v in lanes[st])
        robot = compose(start, relative(odom0, tuple(r['robot'])))
        segs = []
        for v in r['lines']:
            q0 = compose(start, relative(odom0, (v[0], v[1], 0.0)))[:2]
            q1 = compose(start, relative(odom0, (v[2], v[3], 0.0)))[:2]
            segs.append((q0, q1, tuple(bool(e) for e in v[4:6]) or (True, True)))
        got = row_marks(segs, p, u, OFFSET, GATE, TOL)
        info = {s: side_info(segs, p, u, s) for s in NAMES}
        for s, m in got.items():
            marks.setdefault((st, s), []).append(m)
        if got or a.all:
            off = float((np.asarray(robot[:2]) - p) @ np.array([-u[1], u[0]]))
            txt = ' '.join(
                f'{NAMES[s]}={got.get(s)} n={info[s][0]} ends={info[s][1][:4]}'
                for s in NAMES
            )
            head = f'{r["t"] - first["t"]:6.2f}s {st:7s} x {robot[0]:.3f}'
            print(
                f'{head} off {off:+.3f} yaw {math.degrees(robot[2]):7.1f} '
                f'lines {len(segs)} | {txt}'
            )
            if a.save and eye and (got or a.all):
                kinds = '_'.join(f'{NAMES[s]}-{k}' for s, (k, _) in got.items())
                name = f'{r["t"] - first["t"]:06.2f}_{st}_{kinds}.png'
                save_frame(os.path.join(a.save, name), r, eye, f'{head} {got}')
    print('[peek] 쪽별 모음 (종류, 옆 거리 m) -> 확정 (6 장 5 mm)')
    for (st, s), ms in sorted(marks.items()):
        vals = [(k, round(d, 3)) for k, d in ms]
        firsts = (row_found(ms[:i], K, TOL) for i in range(1, len(ms) + 1))
        got = next((g for g in firsts if g), None)
        fix = row_fix(ms, got, K, TOL, DEPTH)  # 노드처럼: 처음 확정, 그 뒤 바로잡기
        print(f'  {st} {NAMES[s]}: {len(ms)} 장 {vals[:12]} -> {got} 바로잡음 {fix}')


if __name__ == '__main__':
    main()
