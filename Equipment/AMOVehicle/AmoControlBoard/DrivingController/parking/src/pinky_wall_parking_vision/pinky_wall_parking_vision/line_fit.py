"""src/pinky_wall_parking_vision/pinky_wall_parking_vision/line_fit.py

바닥 격자의 선 칸 -> 직선 (방향·위치 = 그 선의 칸 전체)

역할: 위에서 본 선 마스크 (line_slot.top_view 격자) 에서 직선을 찾아 (방향, 거리, 보인 구간) 으로 낸다. ROS 미사용.
방법: 1. HoughLinesP 선분은 "어느 칸들이 같은 선인가" 를 고르는 데만 쓴다 (방향·위치는 선분에서 가져오지 않음).
         선분은 테이프 폭 안에서 비스듬히 놓일 수 있어 방향이 선분마다 다르다 (12-09 실물: 0.45 m 넘게 보인
         차선의 방향이 가장 긴 선분 기준으로는 영상마다 -1.7 ~ +1.9 deg, 칸 확정 실패·주차 방향 오차의 원인)
      2. 긴 선분부터: 선분 두 끝이 이미 있는 선의 띠 (그 선의 잰 반폭 + merge_d) 안이면 그 선의 조각, 아니면 새 선.
         선분의 방향은 보지 않음 (두 끝이 띠 안이면 방향 차는 저절로 묶임). 반폭을 더하는 이유: 선분은 테이프
         가장자리에도 놓이므로 선 가운데에서 반폭까지는 같은 테이프 (실물 12-09: 반폭 없이 merge_d 만 쓰면 쌓은 지도의
         3 장 중 2 장에서 한 테이프가 선 2 개로 나옴). 거리는 선분 끝에서 선까지 수직으로 잼 (격자 원점과 무관)
      3. 선마다 그 선분들 둘레 (merge_d) 의 선 칸 전체에 직선을 맞춤 (주성분 = 수직 거리 제곱합 최소).
         그 선 둘레의 칸을 다시 모아 (선분이 테이프 한쪽에 치우쳐 있어도 선 가운데로) 선 폭 안의 칸만으로 한 번 더:
         선 가운데 = 수직 거리의 중앙값, 반폭 = 편차 중앙값의 2 배 (폭이 고른 띠에서는 편차 중앙값 = 폭 / 4. 잰 값).
         폭 밖의 칸 (만나는 다른 선의 뿌리: 나눔 선이 차선·연석 선에 한쪽에서만 붙음) 이 선을 기울이지 않게 함
      보인 구간 (s0, s1) 은 선분 끝을 맞춘 방향에 내린 범위. 새 설정값 없음 (LineParams 의 merge_d, res 만 씀).
      한계: 칸을 모으는 띠 반폭이 merge_d (8 mm) 로 고정. 가상 선 폭 4 ~ 20 mm 는 선 1 개·가운데 0.1 mm 안,
            30 mm 는 여러 선으로 갈림 (test_line_fit). 실물 테이프 10 mm 는 격자에서 10 ~ 14 mm 로 보임
      lines_ahead = 한 장의 선을 앞 거리까지 잘라 지도 좌표로 (각 선의 가까운 끝 앞 거리와 함께)
실행: 라이브러리 (line_extract 의 사진 한 장 선, line_map 의 사진 선·쌓은 지도 선이 모두 이 함수 하나를 씀)
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import math  # 각도

# --- 외부 라이브러리 ---------------------------------------------------------------
import cv2  # 선분 검출, 띠 그리기
import numpy as np  # 배열


def near_cells(top, segs, lp):
    """Return ground points (N x 2, m) of the line cells within merge_d of the segments
    [(x0, y0, x1, y1), ...] (m).
    """
    g = np.rint(
        (np.asarray(segs, dtype=float).reshape(-1, 2) + [0.0, lp.side]) / lp.res
    ).astype(int)
    r = int(round(lp.merge_d / lp.res))  # 띠 반폭 (칸)
    c0, r0 = np.maximum(g.min(axis=0) - r, 0)  # 선분을 둘러싼 조각만 봄
    c1, r1 = g.max(axis=0) + r + 1
    sub, band = top[r0:r1, c0:c1], np.zeros(top[r0:r1, c0:c1].shape, np.uint8)
    for (ax, ay), (bx, by) in (g - [c0, r0]).reshape(-1, 2, 2).tolist():
        cv2.line(band, (ax, ay), (bx, by), 255, 2 * r + 1)
    rows, cols = np.nonzero((sub > 0) & (band > 0))
    return np.column_stack([(cols + c0) * lp.res, (rows + r0) * lp.res - lp.side])


def axis(pts):
    """Return (theta in [0, pi), d) of the least-squares line through the points
    (principal axis, n.p = d).
    """
    m = pts.mean(axis=0)
    e = np.linalg.eigh(np.cov((pts - m).T))[1][:, 1]  # 주성분 방향
    th = math.atan2(e[1], e[0]) % math.pi
    return th, float(-math.sin(th) * m[0] + math.cos(th) * m[1])


def in_width(pts, th):
    """Return (points inside the measured line width, half width m): median offset +- 2
    x median deviation.
    """
    off = pts @ [-math.sin(th), math.cos(th)]  # 수직 거리
    dev = np.abs(off - np.median(off))  # 선 가운데에서 떨어진 정도
    half = 2.0 * float(np.median(dev))  # 고른 띠: 편차 중앙값 = 폭 / 4
    return pts[dev <= half], half


def fit(top, segs, lp):
    """Return (theta, d, s0, s1, half width) fitted to the line cells around the member
    segments.
    """
    ends, half = np.asarray(segs, dtype=float).reshape(-1, 2), 0.0  # 선분 끝점들
    pts = near_cells(top, segs, lp)
    th, d = axis(pts if len(pts) > 2 else ends)  # 선분 둘레의 칸 전체
    e = np.array([math.cos(th), math.sin(th)])
    n = np.array([-math.sin(th), math.cos(th)])
    s = ends @ e
    pts = near_cells(
        top, [(*(e * s.min() + n * d), *(e * s.max() + n * d))], lp
    )  # 맞춘 선 둘레로 다시
    if len(pts) > 2:
        pts, half = in_width(pts, th)  # 선 폭 안의 칸만
        th, d = axis(pts)
    s = ends @ [math.cos(th), math.sin(th)]
    return th, d, float(s.min()), float(s.max()), half


def fit_lines(top, lp):
    """Return ground lines [(theta, d, s0, s1)] (direction theta in [0, pi), n.p = d,
    extent s0..s1).
    """
    segs = cv2.HoughLinesP(
        top,
        1,
        math.radians(0.5),
        30,
        minLineLength=int(lp.min_len / lp.res),
        maxLineGap=6,
    )
    if segs is None:
        return []
    segs = (
        segs.reshape(-1, 4) * lp.res - [0.0, lp.side, 0.0, lp.side]
    ).tolist()  # 끝점 (base, m)
    lines = []  # [첫 선분으로 맞춘 선, 선분들]
    for sg in sorted(
        segs, key=lambda g: -math.hypot(g[2] - g[0], g[3] - g[1])
    ):  # 긴 선분부터
        for (lt, ld, _, _, half), members in lines:
            off = [
                -math.sin(lt) * x + math.cos(lt) * y - ld for x, y in (sg[:2], sg[2:])
            ]  # 두 끝 -> 선 수직 거리
            if (
                max(map(abs, off)) < half + lp.merge_d
            ):  # 두 끝이 그 선의 띠 안 = 그 선의 조각
                members.append(sg)
                break
        else:
            lines.append((fit(top, [sg], lp), [sg]))
    return [
        (first if len(members) == 1 else fit(top, members, lp))[:4]
        for first, members in lines
    ]


def lines_ahead(pose, top, far, lp):
    """Return the lines of one image's line mask top (taken at map pose) up to far
    ahead, in the map frame: [((theta, d, s0, s1), ahead)], ahead = how far (m) in
    front of the robot the closer end of the line is.
    """
    c, s, out = math.cos(pose[2]), math.sin(pose[2]), []
    cut = np.ascontiguousarray(top[:, : int(far / lp.res) + 1])  # 앞 far 까지
    for th, d, s0, s1 in fit_lines(cut, lp):
        e, n = (math.cos(th), math.sin(th)), (-math.sin(th), math.cos(th))
        ends = [(e[0] * v + n[0] * d, e[1] * v + n[1] * d) for v in (s0, s1)]
        q = [(pose[0] + c * x - s * y, pose[1] + s * x + c * y) for x, y in ends]
        t = math.remainder(th + pose[2], math.pi) % math.pi  # 지도 방향 [0, pi)
        e, n = (math.cos(t), math.sin(t)), (-math.sin(t), math.cos(t))
        a, b = sorted(e[0] * x + e[1] * y for x, y in q)
        dd = n[0] * q[0][0] + n[1] * q[0][1]
        out.append(((t, dd, a, b), min(x for x, _ in ends)))
    return out
