#!/usr/bin/env python3
"""tools/real/perp_end_check.py

직각 주차가 옆으로 치우쳤을 때 "칸을 잘못 잡음" 과 "주차 주행 중 odom 이 밀림" 을 실물 bag 으로 가르기

역할: lot_drive/debug 의 slot_found (칸 확정, 로봇 정지) 와 parked (주차 끝) 두 시점을 찾아
      1. 끝 자리 옆 오차 (카메라): 주차한 채 서 있는 동안의 영상에서 로봇 진행 방향과 나란한 선 (칸 양옆 나눔 선,
         뒤쪽 줄까지 이어진 부분) 의 옆 거리 -> 로봇이 두 선 가운데에서 얼마나 치우쳤는지, 두 선 간격 (칸 폭)
      2. 주차 주행 중 odom 오차 (라이다): 두 시점의 라이다 점을 odom 좌표에서 맞춤 (odom_drift 와 같은 계산)
      -> 1 의 치우침에서 2 를 빼면 칸을 잘못 잡은 몫 (끝 자리의 odom 오차는 로그의 DRIVE end 값)
방법: 1 은 line_check 와 같음 (로봇 자세 (0, 0, 0) 고정, 0.2 s 마다 선 지도에 쌓음, 가림 처리 없음).
      2 는 odom_drift.cloud / thin / fit 을 그대로 씀. 옆 거리 부호: 오른쪽 +
실행: cd ~/pinky_wall_parking && source install/setup.bash &&
      PYTHONNOUSERSITE=1 python3 tools/real/perp_end_check.py <bag>
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import argparse  # 인자
import glob  # mcap 파일
import json  # 기록
import math  # 각도
import os  # 경로
import sys  # 같은 폴더 도구 경로

# --- 외부 라이브러리 ---------------------------------------------------------------
import cv2  # 영상 풀기
import numpy as np  # 배열

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from bag_decode import load  # noqa: E402
from bag_msgs import dec_image, dec_string  # noqa: E402
from bag_read import read_mcap  # noqa: E402
from odom_drift import cloud, fit, thin  # noqa: E402
from pinky_wall_parking_vision.line_map import LineMap  # noqa: E402

REPO = os.path.dirname(os.path.dirname(HERE))
CAM = os.path.join(REPO, 'src/pinky_wall_parking_vision/config/camera_pinky1.yaml')
PERIOD, TOL, REST = 0.2, 0.005, 0.3  # 영상 간격, 지도 칸, 멈춘 뒤 기다림 (s)


def event_times(bag):
    """Return {event: time} of the lot_drive/debug records (first of each event)."""
    out = {}
    for f in sorted(glob.glob(os.path.join(bag, '*.mcap'))):
        for _, _, d in read_mcap(f, {'/lot_drive/debug'}):
            rec = json.loads(dec_string(d))
            out.setdefault(rec.get('event'), rec.get('t'))
    return out


def side_lines(ev, t0, deg):
    """Return per image the lines along the robot heading seen from t0 on:
    [(side mm (right +), angle deg, length mm)], the robot standing.
    """
    lmap, img_t, rows = LineMap.with_camera(CAM, TOL), -1e9, []
    for t, data in ev['img']:
        if t < t0 or t - img_t < PERIOD:
            continue
        img_t = t
        bgr = cv2.imdecode(
            np.frombuffer(dec_image(data)[1], np.uint8), cv2.IMREAD_COLOR
        )
        if bgr is None:
            continue
        lmap.add(cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB), (0.0, 0.0, 0.0), [])
        got = []
        for th, d, s0, s1 in lmap.lines():
            flip = -1.0 if math.cos(th) < 0 else 1.0  # 방향을 앞쪽으로
            ang = math.degrees(math.atan2(flip * math.sin(th), flip * math.cos(th)))
            if abs(ang) <= deg:
                got.append((-flip * d * 1000, ang, abs(s1 - s0) * 1000))
        rows.append(sorted(got))
    return rows


def report_side(rows, min_len):
    """Print the last image's lines and the median nearest line on each side."""
    if not rows:
        print('[end] 주차 뒤 영상 없음 (녹화가 일찍 끝남)')
        return
    text = ' | '.join(
        f'옆 {s:+.1f} mm {a:+.1f} deg 길이 {n:.0f}' for s, a, n in rows[-1]
    )
    print(f'[end] 영상 {len(rows)} 장, 마지막 장의 나란한 선: {text or "없음"}')
    near = {}
    for name, sign in (('왼쪽', -1), ('오른쪽', 1)):
        best = [
            min(
                (g for g in r if sign * g[0] > 0 and g[2] >= min_len),
                key=abs_side,
                default=None,
            )
            for r in rows
        ]
        best = [g for g in best if g is not None]
        if best:
            near[name] = float(np.median([g[0] for g in best]))
            ang = float(np.median([g[1] for g in best]))
            print(f'[end]   {name} 선: 옆 {near[name]:+.1f} mm, 각도 {ang:+.2f} deg')
    if len(near) == 2:
        mid = (near['왼쪽'] + near['오른쪽']) / 2  # 두 선 가운데 (로봇 기준, 오른쪽 +)
        way = '왼쪽' if mid > 0 else '오른쪽'
        print(
            f'[end]   두 선 간격 {near["오른쪽"] - near["왼쪽"]:.1f} mm, '
            f'로봇은 두 선 가운데에서 {way}으로 {abs(mid):.1f} mm'
        )


def abs_side(g):
    """Sort key: distance of a line from the robot centre."""
    return abs(g[0])


def report_drift(ev, tfs, t_found, t_end, a):
    """Print the odom error between the two standing moments (lidar, odom_drift)."""
    od = np.array(ev['odom'])
    od[:, 3] = np.unwrap(od[:, 3])
    ca = thin(cloud(ev, tfs, od, t_found, t_found + a.win, a.laser_yaw, a.rmin))
    cb = thin(cloud(ev, tfs, od, t_end, t_end + a.win, a.laser_yaw, a.rmin))
    if len(ca) < 30 or len(cb) < 30:
        print(f'[end] 라이다 점 부족 (확정 {len(ca)}, 끝 {len(cb)})')
        return
    rot, tr, n, rms = fit(ca, cb)
    pe = tuple(
        float(np.interp(t_end + a.win / 2, od[:, 0], od[:, i])) for i in (1, 2, 3)
    )
    dx, dy = rot @ np.array(pe[:2]) + tr - np.array(pe[:2])
    fwd = dx * math.cos(pe[2]) + dy * math.sin(pe[2])
    left = -dx * math.sin(pe[2]) + dy * math.cos(pe[2])
    yaw = math.degrees(math.atan2(rot[1, 0], rot[0, 0]))
    print(
        f'[end] 주차 주행 중 odom 오차 (실제 - odom, 끝 자세 기준): 앞 {fwd * 1000:+.1f} '
        f'왼쪽 {left * 1000:+.1f} mm, 각도 {yaw:+.2f} deg | 맞은 점 {n}/{len(cb)}, '
        f'남은 어긋남 {rms * 1000:.1f} mm'
    )


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('bag')
    ap.add_argument('--laser-yaw', type=float, default=-2.2)  # 실물 핑키 (lot_real)
    ap.add_argument('--rmin', type=float, default=0.12)  # 이보다 가까운 점은 안 씀
    ap.add_argument('--win', type=float, default=0.5)  # 라이다 점 모으는 구간 (s)
    ap.add_argument('--deg', type=float, default=20.0)  # 진행 방향과 이 각도 안인 선
    ap.add_argument('--min-len', type=float, default=40.0)  # 이 길이 (mm) 이상인 선
    a = ap.parse_args()
    bag = os.path.expanduser(a.bag).rstrip('/')
    times = event_times(bag)
    found, parked = times.get('slot_found'), times.get('parked')
    if found is None or parked is None:
        raise SystemExit(f'slot_found / parked 기록 없음: {sorted(map(str, times))}')
    ev, tfs = load(bag)
    last = ev['scan'][-1][0]
    print(
        f'[end] 확정 뒤 주차 {parked - found:.1f} s, 주차 뒤 녹화 {last - parked:.1f} s'
    )
    report_side(side_lines(ev, parked + REST, a.deg), a.min_len)
    report_drift(ev, tfs, found, min(parked + REST, last - a.win), a)


if __name__ == '__main__':
    main()
