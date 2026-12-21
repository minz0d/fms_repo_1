"""tools/real/bag_frame.py - bag 영상 한 장의 부분 그리기 (라이다 스캔, 상태 글자) 와 h264 다시 압축

역할: bag_video.py 가 장마다 부르는 그리기 (draw_path, draw_scan, status_text) 와 끝난 영상의 ffmpeg 다시 압축
      (reencode). (bag_video.py 에서 나눔, 파일 200 줄 규칙)
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import math  # 각도
import os  # 파일 바꾸기
import shutil  # ffmpeg 찾기
import subprocess  # ffmpeg 다시 압축

# --- 외부 라이브러리 ---------------------------------------------------------------
import cv2  # 그리기
import numpy as np  # 배열
from bag_decode import (  # 자세 곱, 라이다 장착 자세, 시각 t 의 odom
    compose,
    mount,
    odom_at,
)
from bag_draw import (
    COL,  # 색, 판 크기, 상태 이름
    MAP,
    H,
)
from bag_text import PARK_KO, SEARCH_KO, state_ko


def draw_path(img, view, path, segs, k):
    """Draw the planned path parts: forward green, reverse pink, part k (now) thick."""
    for j, (d, a, b) in enumerate(segs):
        pts = np.array([view.px(x, y) for x, y, _ in path[a : b + 1]], np.int32)
        cv2.polylines(
            img,
            [pts],
            False,
            COL['path'] if d > 0 else COL['rev'],
            4 if j == k else 1,
            cv2.LINE_AA,
        )


def draw_scan(img, view, od, scan, lidar, tf_static):
    """Draw one lidar scan (red) at the odom pose of its time; lidar caches the mount
    pose per frame.
    """
    st, frame, a0, da, rmin, rmax, r = scan
    if frame not in lidar:
        lidar[frame] = mount(tf_static, frame)
    sensor = compose(odom_at(od, st), lidar[frame])
    a = sensor[2] + a0 + da * np.arange(len(r))
    ok = np.isfinite(r) & (r > rmin) & (r < min(rmax, 2.0))
    for x, y in zip(
        sensor[0] + r[ok] * np.cos(a[ok]),
        sensor[1] + r[ok] * np.sin(a[ok]),
        strict=False,
    ):
        c = view.px(x, y)
        if c[0] < MAP - 2:  # 오른쪽 글자 칸에는 안 그림
            cv2.circle(img, c, 2, COL['scan'], -1)


def status_text(tx, dt, speed, state, gear, cmd):
    """Add the right-side status lines (time, search / park state, path part, command)
    and the legend.
    """
    search, s_age, park, p_age = state
    x0, y0, dim = MAP + 15, 448, (170, 170, 170)
    if tx.ko:
        s_name, s_what = state_ko(SEARCH_KO, search)
        p_name, p_what = state_ko(PARK_KO, park)
        tx.add(f'시각 {dt:6.1f} s   (x{speed:g})', (x0, y0))
        tx.add(
            f'탐색: {s_name}' + (f'   {s_age:.1f} s 째' if search else ''),
            (x0, y0 + 42),
            24,
        )
        tx.add(s_what, (x0 + 20, y0 + 70), 18, dim)
        tx.add(
            f'주차: {p_name}' + (f'   {p_age:.1f} s 째' if park else ''),
            (x0, y0 + 112),
            24,
        )
        tx.add(p_what, (x0 + 20, y0 + 140), 18, dim)
        if gear:
            tx.add(
                f'계획 경로: 구간 {gear[0]} / {gear[1]}  '
                + ('전진' if gear[2] > 0 else '후진')
                + (
                    ''
                    if park in ('DRIVE', 'ALIGN')
                    else '  (아직 출발 전)'
                    if park in ('PLAN', 'READY')
                    else ''
                ),
                (x0, y0 + 182),
                22,
                COL['path'] if gear[2] > 0 else COL['rev'],
            )
        if cmd is not None:
            tx.add(
                f'속도 명령  앞뒤 {cmd[0] * 1000:+4.0f} mm/s   회전 '
                f'{math.degrees(cmd[1]):+5.1f} deg/s',
                (x0, y0 + 218),
                20,
            )
        tx.add(
            '빨강 라이다   파랑 지나온 자취   흰 사각형 로봇 (점 = 앞)   노랑 찾은 칸   주황 이웃 물체',
            (10, H - 30),
            16,
        )
        tx.add(
            '계획 경로: 초록 전진 · 분홍 후진 · 굵은 선 = 지금 구간   격자 10 cm',
            (10, H - 8),
            16,
        )
    else:
        tx.add(f't {dt:6.1f} s   (x{speed:g})', (x0, y0))
        tx.add(
            f'search: {search or "-"}' + (f'  ({s_age:.1f} s)' if search else ''),
            (x0, y0 + 40),
        )
        tx.add(
            f'park:   {park or "-"}' + (f'  ({p_age:.1f} s)' if park else ''),
            (x0, y0 + 80),
        )
        if cmd is not None:
            tx.add(
                f'cmd v {cmd[0] * 1000:+5.0f} mm/s  w '
                f'{math.degrees(cmd[1]):+5.1f} deg/s',
                (x0, y0 + 120),
                19,
            )
        tx.add(
            'red lidar | blue trail | yellow slot | green path | orange object '
            'cells | grid 10 cm',
            (10, H - 12),
            14,
        )


def reencode(tmp, out):
    """Re-encode tmp to h264 at out with ffmpeg if available, else keep the mp4v file as
    out.
    """
    ff = shutil.which('ffmpeg')
    if (
        ff
        and subprocess.run(
            [
                ff,
                '-nostdin',
                '-loglevel',
                'error',
                '-y',
                '-i',
                tmp,
                '-c:v',
                'libx264',
                '-preset',
                'veryfast',
                '-crf',
                '28',
                '-pix_fmt',
                'yuv420p',
                out,
            ]
        ).returncode
        == 0
    ):
        os.remove(tmp)
    else:
        os.replace(tmp, out)  # ffmpeg 없으면 mp4v 그대로
