"""src/pinky_wall_parking_maneuver/pinky_wall_parking_maneuver/free_corner.py

화살표 한 바퀴 (lot_free): 따라가는 선이 끝나는 모서리에서 한쪽으로 꺾인 선 = 꺾음 화살표의 꼬리와 방향

역할: lot_free_corner 가 영상 한 장의 바닥 선마다 부름. ROS 미사용.
      12-16 실물 arrowchk_peek_x2_3: 세로 구간에서 로봇이 화살표 선보다 약 5 cm 옆으로 달려 (첫 꺾음 화살표를
      볼 때의 앞뒤 오차가 90 도 꺾은 뒤 옆 오차가 됨, 추정) 둘째 꺾음 화살표의 머리가 화면 옆 끝에 걸림:
      머리와 꼬리가 함께 보인 거리 2.8 cm (계산 11.8 cm), 5 장 (확정 6 장) -> 지도 길. 꼬리 (몸통 선이
      꺾이는 모서리) 와 꺾인 선의 앞부분은 옆 어긋남과 상관없이 약 21 cm 동안 보임 (실물 카메라 계산).
방법: 꺾음 화살표 = 몸통 선 (가는 방향) + 모서리에서 꺾인 선 (끝에 머리). 영상 한 장에서
      - A = 따라가는 선 (p, u) 과 나란한 쪽 (짝 각 gate 안) 선, 가는 쪽 끝이 진짜 선 끝 (floor_lines)
      - B = 나란하지 않은 선. A 와 B 의 직선이 만나는 점 X 가 모서리: A 가 X 에서 끝나고 (끝이 X 에서 short
        안, X 너머로 이어지는 나란한 선 없음), B 가 X 에서 한쪽으로만 나감 (가까운 끝이 A 직선에서 short 안,
        먼 끝은 short 밖). short = 선 뽑기가 잡는 가장 짧은 선 (그보다 짧게 이어진 선은 어차피 안 보임).
      - 한 모서리에서 양쪽으로 나가면 (T 자, 십자) 화살표가 아님 -> 서로 반대 방향인 후보가 있으면 없음.
      꼬리 = X, 방향 = X 에서 B 의 먼 끝 쪽. 머리 자리는 여기서 모름 (lot_free_corner 가 지도 화살표 길이로).
실행: 라이브러리 (lot_free_corner, test_free_corner)
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import math  # 각도

# --- 외부 라이브러리 ---------------------------------------------------------------
import numpy as np  # 벡터


def split(segs, u, gate):
    """Return (along, across) of segs [((x0, y0), (x1, y1)[, (end0, end1)])]: along =
    [(a, b, real_b)] lines parallel to unit u within gate, turned so that a -> b goes
    with u (real_b = b is a true line end), across = [(a, b)] the others.
    """
    along, across = [], []
    for a, b, *real in segs:
        real = real[0] if real else (True, True)
        a, b = np.asarray(a, float), np.asarray(b, float)
        d = b - a
        if abs(float(d @ u)) < math.cos(gate) * float(np.linalg.norm(d)):
            across.append((a, b))
        elif float(d @ u) >= 0.0:
            along.append((a, b, bool(real[1])))
        else:
            along.append((b, a, bool(real[0])))
    return along, across


def corner_of(a, b, c, d, short):
    """Return (X (2,), unit v (2,)) if line a -> b ends at its crossing X with line
    c-d and c-d leaves X to one side only (v), else None.
    """
    ua, ub = (b - a) / np.linalg.norm(b - a), (d - c) / np.linalg.norm(d - c)
    na = np.array([-ua[1], ua[0]])
    den = float(ub @ na)
    x = c + ub * (float((a - c) @ na) / den)  # 두 직선이 만나는 점 (나란하지 않음)
    if abs(float(ua @ (b - x))) > short:
        return None  # A 가 X 에서 안 끝남
    side = sorted((float((q - x) @ na) for q in (c, d)), key=abs)
    if abs(side[0]) > short or abs(side[1]) <= short:
        return None  # B 가 X 에서 시작하지 않음, 또는 X 를 가로지름
    far = c if abs(float((c - x) @ na)) > abs(float((d - x) @ na)) else d
    return x, (far - x) / np.linalg.norm(far - x)


def corner_mark(segs, p, u, gate, short):
    """Return (X (2,), unit v (2,)) of the turn corner in one image's floor lines segs
    (odom) ahead on the line (p, u): where a line along u ends and one line leaves to
    one side (v), None if there is none or lines leave to both sides.
    """
    u = np.asarray(u, float)
    along, across = split(segs, u, gate)
    found = []
    for a, b, real in along:
        if not real:
            continue
        for c, d in across:
            got = corner_of(a, b, c, d, short)
            if got is None:
                continue
            x, ua = got[0], (b - a) / np.linalg.norm(b - a)
            na = np.array([-ua[1], ua[0]])
            if any(  # X 너머로 이어지는 나란한 선 (십자)
                abs(float((f - x) @ na)) <= short and float((f - x) @ ua) > short
                for _, f, _ in along
            ):
                continue
            found.append(got)
    if not found or any(float(v @ w) < 0.0 for _, v in found for _, w in found):
        return None
    x = np.mean([q for q, _ in found], axis=0)
    v = np.mean([w for _, w in found], axis=0)
    return x, v / np.linalg.norm(v)
