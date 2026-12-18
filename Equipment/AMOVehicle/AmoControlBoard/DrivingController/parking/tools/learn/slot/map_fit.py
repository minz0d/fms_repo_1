"""tools/learn/slot/map_fit.py - 주차장 도면 선을 한 주행의 선 지도에 맞추고 영상마다 도면 정답을 그림

역할: 도면 (시뮬 장면 yaml 의 lines) 에서 선까지 거리 그림을 만들고 (Plan), 한 주행에서 룰이 모아 맞춘 선
      (LineMap.lines, 탐색 시작 자세 기준) 을 도면에 맞추는 (x, y, yaw) 하나를 찾는다 (fit: 점 -> 가장 가까운
      도면 선 거리를 줄이는 반복 최소 제곱, 맞춤 거리 한도를 단계마다 좁힘). 그 자세로 영상마다 도면 선을
      로봇 바닥 격자에 그린다 (label: 1 선, 0 아님, ignore = 가림·화살표·선 둘레 띠).
띠: 카메라 기울기를 하나로 못 정해 (10.0 ~ 10.3 도) 먼 곳일수록 바닥 점이 앞뒤로 밀림 -> 선 둘레 정답 없음
    띠 = band + (r^2 + h^2) / h * tilt_err (r = 카메라에서 앞 거리, h = 카메라 높이). ROS 미사용.
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import math  # 각도

# --- 외부 라이브러리 ---------------------------------------------------------------
import cv2  # 거리 그림, 격자 옮기기
import numpy as np  # 배열
import yaml  # 도면 읽기
from pinky_wall_parking_vision.map_math import grid_affine  # 로봇 격자 칸 -> 좌표


def segments(scene_file, soft):
    """Return ((N, 5) parking line segments, (M, 5) soft segments) x0 y0 x1 y1 width
    of a scene yaml and the N parking line names (soft = name prefixes of lines used
    only for the fit, e.g. arrows).
    """
    with open(scene_file) as f:
        sc = yaml.safe_load(f)
    hard, weak, names = [], [], []
    for ln in sc['lines']:
        seg = [*ln['p0'], *ln['p1'], ln['width']]
        if ln['name'].startswith(tuple(soft)):
            weak.append(seg)
        else:
            hard.append(seg)
            names.append(ln['name'])
    return np.reshape(hard, (-1, 5)), np.reshape(weak, (-1, 5)), names


class Plan:
    """Distance-to-line-edge images of the scene (board frame, res m per pixel, 0 on
    a line of its own width); segs / hard_segs = (N, 4) centre lines for the fit.
    """

    def __init__(self, hard, weak, res, pad):
        allx = np.concatenate([hard, weak])
        self.res = res
        self.org = np.array([allx[:, [0, 2]].min(), allx[:, [1, 3]].min()]) - pad
        top = np.array([allx[:, [0, 2]].max(), allx[:, [1, 3]].max()]) + pad
        self.shape = tuple(int(v) for v in np.ceil((top - self.org) / res)[::-1])
        self.hard, self.weak = self.dist(hard), self.dist(weak)
        self.segs, self.hard_segs = allx[:, :4], hard[:, :4]

    def dist(self, segs):
        """Return the distance image (m) to the edge of the nearest line (widths of
        the scene yaml; one distance transform per width).
        """
        out = np.full(self.shape, np.inf, np.float32)
        for w in np.unique(segs[:, 4]):
            img = np.full(self.shape, np.iinfo(np.uint8).max, np.uint8)  # 선 없음
            for s in segs[segs[:, 4] == w]:
                a, b = ((s[:4].reshape(2, 2) - self.org) / self.res).round().astype(int)
                cv2.line(img, tuple(int(v) for v in a), tuple(int(v) for v in b), 0, 1)
            d = cv2.distanceTransform(img, cv2.DIST_L2, 5) * self.res - w / 2
            out = np.minimum(out, np.maximum(d, 0.0).astype(np.float32))
        return out

    def nearest(self, pts):
        """Return (distance, unit normal from line to point) of points (N, 2) to the
        nearest scene segment.
        """
        a, b = self.segs[None, :, :2], self.segs[None, :, 2:]
        ab = b - a
        t = np.clip(((pts[:, None] - a) * ab).sum(-1) / (ab * ab).sum(-1), 0.0, 1.0)
        q = a + t[..., None] * ab
        d = np.linalg.norm(pts[:, None] - q, axis=-1)
        k = d.argmin(1)
        i = np.arange(len(pts))
        n = pts - q[i, k]
        dn = d[i, k]
        perp = np.stack([-ab[0, k, 1], ab[0, k, 0]], 1)
        perp /= np.linalg.norm(perp, axis=1, keepdims=True)
        n = np.where(dn[:, None] > 1e-9, n / np.maximum(dn, 1e-9)[:, None], perp)
        return dn, n


def points(lines, step, min_len):
    """Return an (N, 2) array of points along map lines (every step)."""
    out = []
    for th, d, s0, s1 in lines:
        if abs(s1 - s0) < min_len:
            continue
        nv = np.array([-math.sin(th), math.cos(th)])
        ev = np.array([math.cos(th), math.sin(th)])
        s = np.arange(min(s0, s1), max(s0, s1) + 1e-9, step)
        out.append(d * nv + s[:, None] * ev)
    return np.concatenate(out) if out else np.zeros((0, 2))


def move(pose, pts):
    c, s = math.cos(pose[2]), math.sin(pose[2])
    return pts @ np.array([[c, s], [-s, c]]) + np.array(pose[:2])


def fit(plan, pts, init, gates, iters, tol):
    """Return (pose, mean inlier distance m, inlier fraction) that moves map points
    onto the scene lines, starting at init (map frame -> board frame); a gate step
    ends when the pose changes by less than tol.
    """
    pose = np.array(init, float)
    for gate in gates:
        for _ in range(iters):
            p = move(pose, pts)
            d, n = plan.nearest(p)
            ok = d < gate
            if ok.sum() < 3:
                return tuple(pose), math.inf, 0.0
            c = p[ok] - pose[:2]  # 맞춤 자세 둘레로 돌림
            jac = np.stack(
                [n[ok, 0], n[ok, 1], n[ok, 0] * -c[:, 1] + n[ok, 1] * c[:, 0]], 1
            )
            dx = np.linalg.lstsq(jac, -d[ok], rcond=None)[0]
            pose += dx
            if np.abs(dx).max() < tol:
                break
    d, _ = plan.nearest(move(pose, pts))
    ok = d < gates[-1]
    return tuple(pose), float(d[ok].mean()) if ok.any() else math.inf, float(ok.mean())


def bands(lp, cam, shape, base, tilt_err):
    """Return the ignore band width (m) of every ground-grid cell (rows = side, cols =
    forward): base + (r^2 + h^2) / h * tilt_err, r = floor distance from the camera.
    """
    v, u = np.mgrid[: shape[0], : shape[1]]
    r = np.hypot(u * lp.res - cam.pos[0], v * lp.res - lp.side - cam.pos[1])
    h = cam.pos[2]
    return base + (r * r + h * h) / h * math.radians(tilt_err)


def label(plan, board_pose, shape, lp, band, hidden, ignore):
    """Return the uint8 label of a frame (rows = side, cols = forward) whose robot is
    at board_pose: 1 on a parking line (scene width), ignore within band of a line
    edge / arrow / hidden.
    """
    org = (plan.org[0], 0.0, plan.org[1], 0.0)  # 도면 거리 그림 원점 (bounds 꼴)
    m = grid_affine(board_pose, lp, org) * np.float32(lp.res / plan.res)  # 칸 -> 그림
    far = float(np.finfo(np.float32).max)  # 거리 그림 밖 = 선 없음
    warp = {'flags': cv2.INTER_LINEAR | cv2.WARP_INVERSE_MAP, 'borderValue': far}
    hard = cv2.warpAffine(plan.hard, m, shape[::-1], **warp)
    weak = cv2.warpAffine(plan.weak, m, shape[::-1], **warp)
    out = np.zeros(shape, np.uint8)
    out[hard <= 0.0] = 1
    out[((hard > 0.0) & (hard <= band)) | (weak <= band) | hidden] = ignore
    return out


def dark_lines(y, gray, win, step):
    """Return line cells of label y darker than the median of the floor cells (y == 0)
    around them (win cells window, median rounded down to steps of step, so a line
    edge as bright as the floor stays): a white line is never darker than the floor,
    so such a line is hidden (an object the lidar misses). The median is not pulled
    up by a bright skirting or room floor like a mean. A line cell with no floor cell
    around cannot be checked and counts as dark (no label rather than a guess).
    """
    floor = (y == 0).astype(np.float32)
    box = {'ddepth': -1, 'ksize': (win, win), 'normalize': False}
    half = cv2.boxFilter(floor, **box) / 2  # 둘레 바닥 칸 수의 반
    top = np.iinfo(np.uint8).max  # 밝기 최대
    med = np.where(half > 0, 0, top).astype(np.float32)  # 바닥 없으면 밝게 (= 뺌)
    for t in range(step, top + 1, step):  # 어두운 쪽부터: 아래 칸 수가 반 안 되는 값
        below = cv2.boxFilter(floor * (gray < t), **box)
        med[(below < half) & (half > 0)] = t
    return (y == 1) & (gray < med)


def cell_points(mask, lp):
    """Return robot-frame points (N, 2) of the true cells of a ground-grid mask."""
    v, u = np.nonzero(mask)
    m = grid_affine((0.0, 0.0, 0.0), lp, (0.0, 0.0, 0.0, 0.0)) * lp.res  # 칸 -> m
    return np.stack([u, v], 1) @ m[:, :2].T + m[:, 2]


def settle(plan, pts, start, mc):
    """Return the board pose of points (N, 2) fitted from start within the small
    gates frame_gates / frame_turn (a last fit), or None when it fails or goes far.
    """
    gates = mc['frame_gates']
    pose, _, share = fit(plan, pts, start, gates, mc['iters'], mc['tol'])
    turn = abs(math.remainder(pose[2] - start[2], 2 * math.pi))
    if share < mc['inlier_min'] or math.dist(pose[:2], start[:2]) > gates[0]:
        return None
    return None if turn > math.radians(mc['frame_turn']) else pose


def refine(plan, rule, lp, start, mc, far):
    """Return settle() of one frame's own rule line cells up to far (the camera's
    sure range), or None with fewer than frame_min cells.
    """
    pts = cell_points(rule[:, : int(far / lp.res) + 1], lp)[:: mc['frame_stride']]
    return settle(plan, pts, start, mc) if len(pts) >= mc['frame_min'] else None
