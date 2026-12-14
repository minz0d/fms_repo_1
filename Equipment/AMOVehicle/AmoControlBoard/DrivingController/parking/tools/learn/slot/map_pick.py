"""tools/learn/slot/map_pick.py - 도면 맞춤의 시작값 후보·고르기·장별 보정 고르기 (label_map 이 씀)

역할: starts = 녹화 odom 시작값 + 지도에서 가장 긴 선들을 도면의 긴 주차 선 (long_seg 이상, 줄 종류 무관) 위에
      놓고 slide 간격으로 민 자세 (룰 확정 칸과 무관, odom 과 같은 쪽 방향만). choose = 맞은 비율이 가장 높은
      자리, other_gap 넘게 떨어진 다른 자리도 amb 안으로 맞으면 odom 시작값에 other_gap 안으로 가까운 자리만
      인정 (아니면 AMBIG). slot_of = 룰 확정 칸이 놓인 도면 칸 (확인용, 평행 칸만). smooth = 장마다 다시 맞춘
      보정을 앞뒤 장 중앙값으로 고르게 (맞춘 장이 창 밖이면 앞뒤 값을 이어 채움). ROS 미사용.
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import math  # 각도

# --- 외부 라이브러리 ---------------------------------------------------------------
import numpy as np  # 벡터
from pinky_wall_parking_maneuver.lot_map import slot_center  # 도면 칸 가운데
from pinky_wall_parking_vision.map_math import compose  # 자세 곱


def starts(plan, names, lines, init, mc):
    """Return fit start candidates [(name, map -> board pose)]: odom, and each of the
    longest map lines laid on every scene parking line of at least long_seg, slid
    along it (any row kind).
    """
    out = [('odom', init)]
    longest = sorted(lines, key=lambda q: -abs(q[3] - q[2]))[: mc['long_lines']]
    for th, d, s0, s1 in longest:
        mid = d * np.array([-math.sin(th), math.cos(th)])
        mid += (s0 + s1) / 2 * np.array([math.cos(th), math.sin(th)])
        for name, seg in zip(names, plan.hard_segs, strict=True):
            a, b = seg[:2], seg[2:]
            size = np.linalg.norm(b - a)
            if size < mc['long_seg']:
                continue
            u = (b - a) / size
            for yaw in (math.atan2(u[1], u[0]) + f - th for f in (0.0, math.pi)):
                if math.cos(yaw - init[2]) <= 0:  # odom 과 반대 방향 = 뒤집힌 자세
                    continue
                c, s = math.cos(yaw), math.sin(yaw)
                moved = np.array([[c, -s], [s, c]]) @ mid
                for k in np.arange(0.0, size, mc['slide']):
                    t = a + u * k - moved
                    out.append((name, (t[0], t[1], yaw)))
    return out


def choose(tries, init, mc):
    """Return (try, other share, note) of the best fit; try = None when two places fit
    alike and odom does not tell them apart (AMBIG).
    """
    best = max(tries, key=lambda q: (q[3], -q[2]))
    gate = mc['other_gap']
    far = [q[3] for q in tries if math.dist(q[1][:2], best[1][:2]) > gate]
    other = max(far or [0.0])
    if other < best[3] - mc['amb']:
        return best, other, ''
    near = [q for q in tries if q[3] >= best[3] - mc['amb']]
    pick = min(near, key=lambda q: math.dist(q[1][:2], init[:2]))
    if math.dist(pick[1][:2], init[:2]) > gate:
        return None, other, 'AMBIG'
    return pick, other, ' (odom 으로 고름)'


def slot_of(core, pose, lot):
    """Return 'name (mm)' of the scene slot nearest to the rule's confirmed slot."""
    if not core.hits:
        return '없음'
    x, y, _ = compose(pose, core.goal()[0])
    d, n = min(
        (math.dist((x, y), slot_center(r, lot.start[2], n)[:2]), n)
        for r in lot.rows.values()
        if r.kind == 'parallel'  # 평행 칸 확정 (탐색 노드) 의 확인용
        for n in r.slots
    )
    return f'{n} ({d * 1000:.0f} mm)'


def smooth(deltas, win, jump):
    """Return (smoothed per-frame corrections (N, 3), indices of jumpy frames): each
    frame takes the median of the refined corrections (None = not refined) within win
    frames around it; frames with none in the window take the values of the nearest
    such frames before / after, joined linearly (zero when no frame is refined). A
    refined frame off its median by more than jump (m) is jumpy. Odom drift changes
    slowly, one frame's fit can be off.
    """
    have = [k for k, q in enumerate(deltas) if q is not None]
    out, odd, got = np.zeros((len(deltas), 3)), [], []
    for k in range(len(deltas)):
        near = [deltas[j] for j in have if abs(j - k) <= win // 2]
        if near:
            out[k] = np.median(near, axis=0)
            got.append(k)
        q = deltas[k]
        if q is not None and math.dist(q[:2], out[k][:2]) > jump:
            odd.append(k)
    if got:  # 창 안에 맞춘 장이 없는 장 = 앞뒤 값을 이음 (끝은 가장 가까운 값)
        idx = np.arange(len(deltas))
        out = np.stack([np.interp(idx, got, out[got, c]) for c in range(3)], 1)
    return out, odd
