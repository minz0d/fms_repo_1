#!/usr/bin/env python3
"""tools/real/odom_drift.py - 주차 주행 동안 odom 이 실제와 얼마나 어긋났는지 bag 의 라이다로 잼

역할: 칸을 확정한 때 (탐색 STOP) 와 주차가 끝난 때, 두 시점의 라이다 점을 odom 좌표로 옮겨 서로 맞춘다.
      벽·이웃 물체는 안 움직이므로, 두 점 묶음이 어긋난 만큼이 그 사이 odom 오차다.
      -> 주차가 옆으로 치우쳤을 때 "칸을 잘못 찾음" 과 "주행 중 odom 이 밀림" 을 가른다.
방법: 각 시점 앞뒤 스캔 여러 장 (로봇 정지 구간) 을 odom 좌표로 모음 -> 끝 묶음을 STOP 묶음에 맞춤 (가까운 점끼리,
      먼 짝은 버리며 반복). 맞춘 변환을 로봇 끝 위치에 적용해 odom 끝 위치와의 차이를 낸다.
출력: 차이 (odom x, y, mm / 각도 deg), 로봇 진행 방향 기준 앞 (+)·왼쪽 (+) mm, 맞은 점 수, 남은 어긋남 (mm)
      "실제 - odom" 부호: 왼쪽 + 이면 로봇이 odom 이 아는 것보다 실제로 더 왼쪽에 있음.
실행: cd ~/pinky_wall_parking && source install/setup.bash &&
      PYTHONNOUSERSITE=1 python3 tools/real/odom_drift.py
      ~/bags/20261208_1647_check2_BC_A_block_1
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import argparse  # 인자
import math  # 각도
import os  # 경로
import sys  # 같은 폴더 도구 경로

# --- 외부 라이브러리 ---------------------------------------------------------------
import numpy as np  # 배열

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import bag_decode as bv  # noqa: E402  bag 읽기


def cloud(ev, tfs, od, t0, t1, laser_yaw, rmin_use):
    """Return lidar points (N, 2) in the odom frame from the scans in [t0, t1]."""
    out, mounts = [], {}
    for t, (st, fr, a0, da, rmin, rmax, r) in ev['scan']:
        if not t0 <= t <= t1:
            continue
        if fr not in mounts:
            m = bv.mount(tfs, fr)
            mounts[fr] = (m[0], m[1], m[2] + math.radians(laser_yaw))
        p = tuple(float(np.interp(st, od[:, 0], od[:, i])) for i in (1, 2, 3))
        s = bv.compose(p, mounts[fr])
        ang = s[2] + a0 + da * np.arange(len(r))
        ok = np.isfinite(r) & (r >= max(rmin, rmin_use)) & (r <= rmax)
        out.append(
            np.column_stack(
                [s[0] + r[ok] * np.cos(ang[ok]), s[1] + r[ok] * np.sin(ang[ok])]
            )
        )
    return np.vstack(out) if out else np.zeros((0, 2))


def thin(p, cell=0.005):
    """Return one point per cell (mean), so that dense near surfaces do not dominate."""
    key = np.round(p / cell).astype(np.int64)
    _, inv = np.unique(key, axis=0, return_inverse=True)
    inv = inv.ravel()
    n = inv.max() + 1
    return (
        np.column_stack([np.bincount(inv, p[:, 0], n), np.bincount(inv, p[:, 1], n)])
        / np.bincount(inv)[:, None]
    )


def fit(a, b, rounds=40):
    """Return (R, t, matched, rms) moving cloud b onto cloud a (trimmed nearest-point
    matching).
    """
    rot, tr, lim = np.eye(2), np.zeros(2), 0.08
    for _ in range(rounds):
        q = b @ rot.T + tr
        d = np.linalg.norm(q[:, None, :] - a[None, :, :], axis=2)
        j = d.argmin(axis=1)
        dist = d[np.arange(len(q)), j]
        keep = dist < lim
        if keep.sum() < 20:
            break
        src, dst = b[keep], a[j[keep]]
        cs, cd = src.mean(axis=0), dst.mean(axis=0)
        u, _, vt = np.linalg.svd((src - cs).T @ (dst - cd))
        rot = vt.T @ np.diag([1.0, np.linalg.det(vt.T @ u.T)]) @ u.T
        tr = cd - rot @ cs
        lim = max(0.015, lim * 0.8)
    q = b @ rot.T + tr
    d = np.linalg.norm(q[:, None, :] - a[None, :, :], axis=2).min(axis=1)
    keep = d < lim
    return (
        rot,
        tr,
        int(keep.sum()),
        float(np.sqrt(np.mean(d[keep] ** 2))) if keep.any() else float('nan'),
    )


def main():
    """Print the odom drift of each bag."""
    ap = argparse.ArgumentParser()
    ap.add_argument('bags', nargs='+')
    ap.add_argument(
        '--laser-yaw', type=float, default=-2.2, help='라이다 장착 yaw 보정 deg'
    )
    ap.add_argument(
        '--rmin',
        type=float,
        default=0.12,
        help='이보다 가까운 라이다 점은 안 씀 (근거리 오차)',
    )
    ap.add_argument(
        '--win', type=float, default=0.6, help='각 시점에서 모으는 스캔 구간 (s)'
    )
    ap.add_argument(
        '--t0',
        type=float,
        default=None,
        help='첫 시점을 직접 지정 (bag 시작 뒤 s). 기본 = 탐색 STOP',
    )
    ap.add_argument(
        '--t1',
        type=float,
        default=None,
        help='둘째 시점을 직접 지정 (bag 시작 뒤 s). 기본 = 주차 DONE/FAIL',
    )
    a = ap.parse_args()
    for b in a.bags:
        b = os.path.expanduser(b).rstrip('/')
        print(f'[drift] 읽는 중: {b}', flush=True)
        ev, tfs = bv.load(b)
        od = np.array(ev['odom'])
        od[:, 3] = np.unwrap(od[:, 3])
        stop = next((t for t, s in ev['search'] if s == 'STOP'), None)
        done = next((t for t, s in ev['park'] if s in ('DONE', 'FAIL')), None)
        first = ev['scan'][0][0]
        stop = first + a.t0 if a.t0 is not None else stop
        done = first + a.t1 if a.t1 is not None else done
        if stop is None:
            print('[drift]   탐색 STOP 없음: 건너뜀', flush=True)
            continue
        end = done if done is not None else ev['scan'][-1][0] - a.win
        ca = thin(cloud(ev, tfs, od, stop, stop + a.win, a.laser_yaw, a.rmin))
        cb = thin(cloud(ev, tfs, od, end, end + a.win, a.laser_yaw, a.rmin))
        print(f'[drift]   점 수: STOP {len(ca)}, 끝 {len(cb)} (맞추는 중)', flush=True)
        if len(ca) < 30 or len(cb) < 30:
            print('[drift]   라이다 점 부족: 건너뜀', flush=True)
            continue
        rot, tr, n, rms = fit(ca, cb)
        pe = tuple(
            float(np.interp(end + a.win / 2, od[:, 0], od[:, i])) for i in (1, 2, 3)
        )
        real = rot @ np.array(pe[:2]) + tr  # STOP 때 odom 좌표로 본 실제 끝 위치
        dx, dy = real - np.array(pe[:2])
        dyaw = math.degrees(math.atan2(rot[1, 0], rot[0, 0]))
        fwd = dx * math.cos(pe[2]) + dy * math.sin(pe[2])
        left = -dx * math.sin(pe[2]) + dy * math.cos(pe[2])
        print(
            f'[drift]   실제 - odom: x {dx * 1000:+.1f} y {dy * 1000:+.1f} mm, 각도 '
            f'{dyaw:+.2f} deg | '
            f'로봇 기준 앞 {fwd * 1000:+.1f} 왼쪽 {left * 1000:+.1f} mm | 맞은 점 '
            f'{n}/{len(cb)}, 남은 어긋남 '
            f'{rms * 1000:.1f} mm',
            flush=True,
        )


if __name__ == '__main__':
    main()
