"""tools/learn/slot/synth_scene.py - 합성 판 장면 (평행 칸 줄, 조명, 물체) 을 뽑고 바닥 밝기를 계산

역할: 칸 인식 학습 시뮬 자료 (synth_data.py) 의 장면 부분. 난수로 장면 하나를 뽑고 (sample), 바닥 점 (판 좌표)
      마다 밝기와 "주차 선" 여부를 낸다 (shade). 물체는 세워진 상자 (높이 h): 시선이 상자를 지나면 그 픽셀은 물체
      (see_object). 카메라·영상 효과는 synth_data.py. 값은 config/seg.yaml synth (코드에 숫자 없음).
좌표: 판 좌표 = 줄 시작이 원점, 줄 방향 +x, 차선 쪽 선 y = 0, 칸은 y < 0 (로봇 오른쪽 = 탐색과 같은 쪽).
실행: 라이브러리 (synth_data.py, test_synth_scene.py)
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
from dataclasses import dataclass, field  # 장면 묶음

# --- 외부 라이브러리 ---------------------------------------------------------------
import numpy as np  # 배열


@dataclass
class Scene:
    lines: list  # 선분 ((ax, ay), (bx, by)) 판 좌표
    line_w: float  # 선 폭 (m)
    line_gray: float  # 선 밝기
    floor: float  # 판 밝기
    grad: tuple  # 밝기 기울기 (gx, gy) 비율 / m
    blobs: list  # 조명 얼룩 (x, y, 반지름, 밝기 변화 비율)
    board: tuple = None  # 판 범위 (x0, x1, y0, y1), None = 끝 없음
    outside: float = 0.0  # 판 밖 밝기
    objects: list = field(
        default_factory=list
    )  # 물체 dict (box, h, gray, mortar, hidden)
    light_min: float = 0.0  # 조명 배수 최소


def uni(rng, r):
    """Return one uniform draw from the range r = [lo, hi]."""
    return float(rng.uniform(r[0], r[1]))


def sample(rng, cfg):
    """Return a random Scene from the config ranges (cfg = seg.yaml synth)."""
    row, fl, ob = cfg['row'], cfg['floor'], cfg['objects']
    n = int(rng.integers(row['slots'][0], row['slots'][1] + 1))
    ln, wd = uni(rng, row['length']), uni(rng, row['width'])
    lines = [((0.0, 0.0), (n * ln, 0.0)), ((0.0, -wd), (n * ln, -wd))]
    lines += [((k * ln, -wd), (k * ln, 0.0)) for k in range(n + 1)]
    ang = rng.uniform(0, 2 * np.pi)
    g = uni(rng, fl['grad'])
    blobs = [
        (
            rng.uniform(-fl['blob_area'], n * ln + fl['blob_area']),
            rng.uniform(-fl['blob_area'], fl['blob_area']),
            uni(rng, fl['blob_r']),
            uni(rng, fl['blob_gain']),
        )
        for _ in range(int(rng.integers(fl['blobs'][0], fl['blobs'][1] + 1)))
    ]
    sc = Scene(
        lines,
        uni(rng, row['line_w']),
        uni(rng, row['line_gray']),
        uni(rng, fl['gray']),
        (g * np.cos(ang), g * np.sin(ang)),
        blobs,
        light_min=fl['light_min'],
    )
    if rng.random() < cfg['board']['p']:
        m = [uni(rng, cfg['board']['margin']) for _ in range(3)]
        sc.board = (
            -m[0],
            n * ln + m[1],
            -wd - m[2],
            uni(rng, cfg['board']['lane_side']),
        )
        sc.outside = uni(rng, cfg['board']['outside_gray'])
    for k in rng.permutation(n)[: int(rng.integers(ob['n'][0], ob['n'][1] + 1))]:
        sx = min(uni(rng, ob['size_x']), ln * ob['fill'])
        sy = min(uni(rng, ob['size_y']), wd * ob['fill'])
        cx, cy = (k + 0.5) * ln + rng.uniform(-1, 1) * (ln - sx) / 2, -wd / 2
        mortar = None
        if rng.random() < ob['mortar_p']:
            mortar = (
                uni(rng, ob['mortar_pitch']),
                uni(rng, ob['mortar_w']),
                uni(rng, ob['mortar_gray']),
            )
        sc.objects.append(
            {
                'box': (cx - sx / 2, cx + sx / 2, cy - sy / 2, cy + sy / 2),
                'gray': uni(rng, ob['gray']),
                'h': uni(rng, ob['height']),
                'mortar': mortar,
                'hidden': bool(rng.random() < ob['hidden_p']),
            }
        )
    return sc


def on_line(sc, x, y):
    """Return the bool array: board points (x, y) lying on a painted line."""
    hit = np.zeros(np.shape(x), bool)
    for (ax, ay), (bx, by) in sc.lines:
        n = float(np.hypot(bx - ax, by - ay))
        ex, ey = (bx - ax) / n, (by - ay) / n
        t, d = (x - ax) * ex + (y - ay) * ey, -(x - ax) * ey + (y - ay) * ex
        hit |= (
            (t >= -sc.line_w / 2)
            & (t <= n + sc.line_w / 2)
            & (np.abs(d) <= sc.line_w / 2)
        )
    return hit


def shade(sc, x, y):
    """Return (gray float array, line bool array) of board points (x, y) on the floor
    (objects not drawn here).
    """
    light = 1.0 + sc.grad[0] * x + sc.grad[1] * y
    for bx, by, r, gain in sc.blobs:
        light = light + gain * np.exp(-((x - bx) ** 2 + (y - by) ** 2) / (2 * r * r))
    light = np.clip(light, sc.light_min, None)
    line = on_line(sc, x, y)
    base = np.where(line, sc.line_gray, sc.floor)
    if sc.board is not None:
        x0, x1, y0, y1 = sc.board
        out = (x < x0) | (x > x1) | (y < y0) | (y > y1)
        base, line = np.where(out, sc.outside, base), line & ~out
    return base * light, line


def see_object(sc, cam, x, y):
    """Return (object index array, -1 = floor; hit x; hit y): the nearest standing box
    (height o['h']) that the sight line from the camera (x, y, z) to floor point (x, y)
    passes through, and where the line first touches it.
    """
    idx, best = np.full(np.shape(x), -1), np.full(np.shape(x), np.inf)
    hx, hy = np.array(x, float), np.array(y, float)
    dx, dy = x - cam[0], y - cam[1]
    with np.errstate(divide='ignore', invalid='ignore'):
        for k, o in enumerate(sc.objects):
            x0, x1, y0, y1 = o['box']
            tx = np.sort(np.stack([(x0 - cam[0]) / dx, (x1 - cam[0]) / dx]), axis=0)
            ty = np.sort(np.stack([(y0 - cam[1]) / dy, (y1 - cam[1]) / dy]), axis=0)
            t0 = np.maximum(np.maximum(tx[0], ty[0]), 1.0 - o['h'] / cam[2])  # 들어감
            t1 = np.minimum(np.minimum(tx[1], ty[1]), 1.0)  # 나옴 (바닥 점까지)
            hit = (t0 <= t1) & (t0 >= 0.0) & (t0 < best)
            idx, best = np.where(hit, k, idx), np.where(hit, t0, best)
            hx = np.where(hit, cam[0] + dx * t0, hx)
            hy = np.where(hit, cam[1] + dy * t0, hy)
    return idx, hx, hy


def object_gray(sc, idx, hx, hy):
    """Return the gray of object pixels (idx >= 0) with the mortar pattern; NaN on the
    floor.
    """
    out = np.full(np.shape(idx), np.nan)
    for k, o in enumerate(sc.objects):
        g = np.full(np.shape(idx), o['gray'])
        if o['mortar']:
            pitch, w, mg = o['mortar']
            g = np.where((np.mod(hx, pitch) < w) | (np.mod(hy, pitch) < w), mg, g)
        out = np.where(idx == k, g, out)
    return out
