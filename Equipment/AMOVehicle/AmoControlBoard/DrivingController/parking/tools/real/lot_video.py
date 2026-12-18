#!/usr/bin/env python3
"""tools/real/lot_video.py - 주차장 주행 bag 을 한 화면 영상 (mp4) 으로: 주차장 그림, 차량 상태, 카메라

역할: 주차장 주행 (lot_drive) bag 하나를 읽어 영상으로 만든다 (읽기만, ROS 없이 numpy·OpenCV).
      평행 칸 판 주행 영상 (bag_video.py) 의 주차장 판.
화면: 왼쪽 = 위에서 본 주차장 (지도 좌표, 가로로 누운 그림: 오른쪽 위 = 입구, 오른쪽 아래 = 출구)
        흰 선 = 지도의 주차선·화살표, 빨강 = 라이다 지금 스캔, 파랑 = 지나온 자취, 흰 사각형 = 차체,
        노랑 사각형 = 탐색이 찾은 빈 칸 (slot_found 기록의 칸 자리, 찾은 순간부터)
      오른쪽 위 = 카메라 영상, 오른쪽 아래 = 시각, 차량 상태 (lot_drive 상태의 한글 이름), 가장 최근 기록
        (엿보기, 줄 확정, 후진, 탐색 시작, 칸 찾음, 주차 끝 등), 속도 명령
방법: 지도 자세 = lot_drive/debug 첫 기록의 지도 자세와 그 시각 odom 으로 odom 전체를 옮김 (그 뒤 노드가
      화살표로 바로잡은 양은 안 넣음 -> 그림과 수 cm 어긋날 수 있음). 영상은 주행 시작 (첫 기록) 부터 마지막
      기록 뒤 END_PAD s 까지.
실행: python3 tools/real/lot_video.py ~/bags/<녹화 폴더> [-o 출력.mp4] [--fps 10] [--speed 2]
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import argparse  # 인자
import glob  # mcap 파일
import json  # 기록 풀기
import os  # 경로
import sys  # 같은 폴더 도구 경로

# --- 외부 라이브러리 ---------------------------------------------------------------
import cv2  # 그리기, 영상
import numpy as np  # 배열

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from bag_decode import compose, latest, load, odom_at  # noqa: E402
from bag_draw import BODY_W, BODY_X, COL, MAP, H, W, rect  # noqa: E402
from bag_frame import draw_scan, reencode  # noqa: E402
from bag_msgs import dec_image, dec_string  # noqa: E402
from bag_read import read_mcap  # noqa: E402
from bag_text import Writer  # noqa: E402
from lot_view import LotView, lot_lines, state_lines  # noqa: E402

END_PAD = 3.0  # 마지막 기록 뒤 더 보여 줄 시간 (s)
PERP = (
    0.18,
    0.15,
)  # 직각 칸 (깊이, 폭 m; perp_search 기본값), 평행 칸은 기록의 잰 크기


def records(bag):
    """Return the lot_drive/debug records [(bag time, record)] in time order."""
    out = []
    for f in sorted(glob.glob(os.path.join(bag, '*.mcap'))):
        for _, t, d in read_mcap(f, {'/lot_drive/debug'}):
            out.append((t, json.loads(dec_string(d))))
    if not out:
        raise SystemExit('lot_drive/debug 기록 없음: 주차장 주행 bag 이 아님')
    return sorted(out, key=lambda r: r[0])


def inverse(p):
    c, s = np.cos(p[2]), np.sin(p[2])
    return -c * p[0] - s * p[1], s * p[0] - c * p[1], -p[2]


def to_map(od, recs, t, p):
    """Return the map pose of odom pose p at time t as the node had it: the map pose
    of the last record (lot_drive keeps it fixed by the arrows it saw) plus the odom
    motion since that record.
    """
    rec, tr = latest(recs, t)
    rec, tr = (rec, tr) if rec else (recs[0][1], recs[0][0])
    return compose(tuple(rec['pose']), compose(inverse(odom_at(od, tr)), tuple(p)))


def render(bag, out, fps, speed):
    ev, tf_static = load(bag)
    recs = records(bag)
    raw = np.array(ev['odom'])
    raw[:, 3] = np.unwrap(raw[:, 3])
    t0 = recs[0][0]
    od = np.array([(t, *to_map(raw, recs, t, p)) for t, *p in raw])  # 지도 자세
    slots = [
        (
            t,
            (
                to_map(raw, recs, t, g['odom']),
                (g.get('length', PERP[0]), g.get('width', PERP[1])),
            ),
        )
        for t, r in recs
        if r.get('event') == 'slot_found' and (g := r.get('goal') or {}).get('odom')
    ]
    t1 = recs[-1][0] + END_PAD
    print(
        f'[lot_video] odom {len(od)}, 스캔 {len(ev["scan"])}, 영상 {len(ev["img"])}, '
        f'기록 {len(recs)}, 찾은 칸 {len(slots)}, 구간 {t1 - t0:.0f} s',
        flush=True,
    )
    view, tx, lines = LotView(), Writer(), lot_lines()
    writer = cv2.VideoWriter(out, cv2.VideoWriter_fourcc(*'mp4v'), fps, (W, H))
    if not writer.isOpened():
        raise SystemExit(f'영상 파일을 못 엶: {out}')
    trail, lidar, n, t = [], {}, 0, t0
    while t <= t1:
        img = np.zeros((H, W, 3), np.uint8)
        view.grid(img)
        for p0, p1 in lines:
            cv2.line(img, view.px(*p0), view.px(*p1), COL['text'], 2, cv2.LINE_AA)
        pose = odom_at(od, t)
        trail.append(view.px(pose[0], pose[1]))
        if len(trail) > 1:
            cv2.polylines(
                img, [np.array(trail, np.int32)], False, COL['trail'], 2, cv2.LINE_AA
            )
        slot, _ = latest(slots, t)
        if slot:
            at, (ln, wd) = slot
            rect(view, img, at, (-ln / 2, ln / 2), wd / 2, COL['slot'], 3)
        scan, ts = latest(ev['scan'], t)
        if scan is not None and t - ts < 0.5:
            draw_scan(img, view, od, scan, lidar, tf_static)
        rect(view, img, pose, BODY_X, BODY_W, COL['body'], 2)
        nose = compose(pose, (BODY_X[1] + 0.03, 0.0, 0.0))
        cv2.arrowedLine(
            img, view.px(*pose[:2]), view.px(*nose[:2]), COL['body'], 2, cv2.LINE_AA
        )
        cv2.rectangle(img, (MAP, 0), (W, H), (0, 0, 0), -1)  # 오른쪽 칸은 글자·카메라
        cv2.line(img, (MAP, 0), (MAP, H), (90, 90, 90), 1)
        jpg, _ = latest(ev['img'], t)
        if jpg is not None:
            cam = cv2.imdecode(np.frombuffer(dec_image(jpg)[1], np.uint8), 1)
            if cam is not None:
                img[10:415, MAP + 10 : MAP + 550] = cv2.resize(cam, (540, 405))
        rec, tr = latest(recs, t)
        cmd, _ = latest(ev['cmd'], t)
        state_lines(tx, t - t0, speed, rec, t - tr, cmd)
        tx.draw(img)
        writer.write(img)
        n += 1
        if n % 100 == 0:
            print(f'[lot_video] {n} 장 ({t - t0:.0f} / {t1 - t0:.0f} s)', flush=True)
        t += speed / fps
    writer.release()
    return n


def main():
    ap = argparse.ArgumentParser(description='주차장 주행 bag -> 한 화면 영상 (mp4)')
    ap.add_argument('bag', help='bag 폴더 (ros2 bag record -o 로 만든 것)')
    ap.add_argument('-o', '--out', help='출력 mp4 (기본: bag 폴더 이름 + _lot.mp4)')
    ap.add_argument('--fps', type=float, default=10.0, help='영상 장/초 (기본 10)')
    ap.add_argument('--speed', type=float, default=2.0, help='빨리 감기 배수 (기본 2)')
    a = ap.parse_args()
    bag = os.path.abspath(os.path.expanduser(a.bag)).rstrip('/')
    out = a.out or bag + '_lot.mp4'
    print(f'[lot_video] 읽는 중: {bag}', flush=True)
    tmp = out + '.mp4v.mp4'
    n = render(bag, tmp, a.fps, a.speed)
    reencode(tmp, out)
    print(
        f'[lot_video] 저장: {out} ({n} 장, {os.path.getsize(out) / 1e6:.1f} MB)',
        flush=True,
    )


if __name__ == '__main__':
    main()
