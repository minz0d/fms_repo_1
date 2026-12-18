"""src/pinky_wall_parking_vision/pinky_wall_parking_vision/arrow_find.py

바닥 화살표 찾기 (선 마스크에서 몸통 + V 머리)

역할: 위에서 본 선 마스크 (line_slot.top_view 격자) 와 그 직선들 (line_fit.fit_lines) 에서 바닥 주행 화살표를
      찾아 (꼬리, 머리 끝) 두 점으로 낸다. 주차장 주행 (lot_drive) 이 화살표 방향으로 가고 지도 자세를 고치는 데
      씀. ROS 미사용.
방법: 1. 몸통 후보 = 길이가 화살표 몸통 길이 범위 (ArrowParams.shaft) 인 직선. 전체가 믿을 거리 (far) 안.
      2. 후보의 두 끝마다 머리 검사: 끝점에서 뒤쪽으로 벌어지는 짧은 선 두 개 (길이 head_len, 몸통과 head_deg)
         자리의 칸이 선인 비율 (두 선 중 작은 쪽). 끝점 자리는 직선 끝이 선 폭 때문에 몇 mm 늘어나 보이므로
         몸통 방향으로 조금씩 옮겨 가며 (tip_back ~ tip_fwd) 가장 높은 자리들의 가운데 (머리 선 폭만큼은
         비율이 같으므로 처음 자리를 고르면 선 폭의 절반쯤 치우침).
      3. 한쪽 끝만 head_min 이상이면 화살표 (그 끝 = 머리). 양쪽 다, 또는 둘 다 아님 = 화살표 아님.
         칸 선은 끝이 다른 선과 직각으로 만나므로 (T, L) 비스듬한 머리 자리의 선 비율이 낮음 (시험: 0.3 미만).
      꺾음 화살표 (L 자) 는 머리가 달린 토막만 화살표로 나옴 (지도의 U 턴 화살표 선도 그 토막).
      모양 값의 출처: 장면 scene_lot_v28.yaml 의 화살표 (몸통 110~120 mm, 머리 선 30 mm, 40 deg,
      선 폭 10 mm).
      영상 한 장 -> 화살표 (ArrowEye.see): 탐색 노드의 선 지도 (line_map.LineMap.with_camera) 와 같은 카메라
      파일·선 뽑기·믿을 거리 (잰 오차 <= tol 인 앞 거리) 를 씀. 여러 장을 쌓지 않음 (화살표 전체가 한 장에 보임).
      라이다가 본 물체 (boxes) 와 그 뒤는 먼저 가림: 세워 둔 핑키의 흰 옆면 + 앞 모서리가 몸통 + 머리로 보였음
      (12-14 WSL arrow_check1, P 줄 칸마다 나눔 선에서 15 mm 안쪽). 물체 모양과 상관없는 규칙 하나 (탐색과 같음).
실행: 라이브러리 (lot_arrow_node, test_arrow_find)
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import math  # 각도
from dataclasses import (
    dataclass,  # 파라미터 묶음
    replace,  # 파라미터 일부 바꾸기
)

# --- 외부 라이브러리 ---------------------------------------------------------------
import numpy as np  # 배열

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_vision.camera_model import load_camera  # 로봇별 카메라 파일
from pinky_wall_parking_vision.floor_lines import floor_lines  # 엿보기용 바닥 선
from pinky_wall_parking_vision.line_extract import (
    ExtractParams,  # 선 뽑기 파라미터
    line_top,  # 선 칸 마스크
)
from pinky_wall_parking_vision.line_fit import fit_lines  # 직선 맞춤
from pinky_wall_parking_vision.line_slot import (
    LineParams,  # 격자
    occluder_mask,  # 물체 가림
)


@dataclass
class ArrowParams:
    shaft: tuple = (0.085, 0.145)  # 몸통 길이 범위 (m, 도면 110~120 + 보임 오차)
    head_len: float = 0.030  # 머리 선 길이 (m, 도면)
    head_deg: float = 40.0  # 머리 선과 몸통 사이 각 (deg, 도면)
    head_min: float = 0.7  # 머리 선 자리의 선 칸 비율 최소
    tip_back: float = 0.010  # 끝점 찾기: 직선 끝에서 안쪽으로 (m, 선 폭)
    tip_fwd: float = 0.004  # 끝점 찾기: 직선 끝에서 바깥으로 (m)


@dataclass
class Arrow:
    tail: tuple  # 꼬리 (x, y) (마스크 좌표, m)
    head: tuple  # 머리 끝 (x, y)
    score: float  # 머리 선 자리의 선 칸 비율 (0~1)


def filled(top, pts, lp):
    """Return the fraction of ground points pts (N x 2, m) that are line cells of the
    top-view mask (outside the mask = not line).
    """
    col = np.rint(pts[:, 0] / lp.res).astype(int)
    row = np.rint((pts[:, 1] + lp.side) / lp.res).astype(int)
    ok = (col >= 0) & (row >= 0) & (col < top.shape[1]) & (row < top.shape[0])
    return float(np.sum(top[row[ok], col[ok]] > 0)) / max(len(pts), 1)


def head_score(top, tip, e, lp, ap):
    """Return the head score at tip for shaft direction e (unit, tail -> tip): the
    smaller line fraction of the two head strokes (tip -> back and sideways).
    """
    a = math.radians(ap.head_deg)
    n = np.array([-e[1], e[0]])
    k = np.arange(lp.res, ap.head_len + lp.res / 2, lp.res)[:, None]  # 끝점 다음부터
    return min(
        filled(top, tip + k * (-e * math.cos(a) + sign * n * math.sin(a)), lp)
        for sign in (1.0, -1.0)
    )


def best_tip(top, end, e, lp, ap):
    """Return (score, tip (2,)) of the best head near a line end: the tip moved along
    e from end - tip_back to end + tip_fwd. The score stays at its best over about
    one line width of shifts (the strokes are that wide), so tip = their middle.
    """
    shifts = np.arange(-ap.tip_back, ap.tip_fwd + lp.res / 2, lp.res)
    scores = np.array([head_score(top, end + e * s, e, lp, ap) for s in shifts])
    best = float(scores.max())
    return best, end + e * float(shifts[scores >= best - 1e-9].mean())


def find_arrows(top, lines, lp, far, ap=None):
    """Return the Arrow list of a top-view mask: lines = fit_lines(top, lp), far = how
    far ahead (m) the mask is trusted (the whole shaft must be nearer).
    """
    ap, out = ap or ArrowParams(), []
    for th, d, s0, s1 in lines:
        if not ap.shaft[0] <= s1 - s0 <= ap.shaft[1]:
            continue
        e, n = (
            np.array([math.cos(th), math.sin(th)]),
            np.array([-math.sin(th), math.cos(th)]),
        )
        a, b = n * d + e * s0, n * d + e * s1  # 직선의 두 끝
        (sa, ta), (sb, tb) = best_tip(top, a, -e, lp, ap), best_tip(top, b, e, lp, ap)
        if (sa >= ap.head_min) == (sb >= ap.head_min):  # 머리가 한쪽에만 있어야 함
            continue
        tail, head, score = (b, ta, sa) if sa > sb else (a, tb, sb)
        if max(tail[0], head[0]) <= far:  # 몸통 전체가 믿을 거리 안
            out.append(Arrow(tuple(tail.tolist()), tuple(head.tolist()), score))
    return out


class ArrowEye:
    """Arrows of one camera image. path = robot camera file ('' = simulator camera),
    tol = line position error (m) up to which the ground ahead is trusted.
    """

    def __init__(self, path, tol, ap=None):
        self.cam, lp = load_camera(path), LineParams()
        self.lp = replace(lp, far=self.cam.depth_range(tol, lp.near, lp.far))
        self.far = self.cam.sure_range(tol, lp.near, self.lp.far)  # 믿을 거리
        self.xp, self.ap = ExtractParams(), ap or ArrowParams()

    def see(self, rgb, boxes=None):
        """Return the Arrow list (robot frame, m) of an RGB image. boxes = objects seen
        by the lidar (line_slot.occluder_mask boxes, robot frame): their pixels and
        the floor behind them are hidden first, so white on an object is no arrow.
        """
        return self.look(rgb, boxes)[0]

    def look(self, rgb, boxes=None):
        """Return (Arrow list, floor lines) of an RGB image (robot frame, m). Lines =
        floor_lines: [((x0, y0), (x1, y1), (end0, end1))] cut at the trusted range far,
        end = a true line end (the arrow lap looks for the parking rows with them,
        lot_free_peek).
        """
        occ = occluder_mask(boxes or [], self.cam, self.lp)
        top = line_top(rgb, occ, self.cam, self.lp, self.xp)
        lines = fit_lines(top, self.lp)
        arrows = find_arrows(top, lines, self.lp, self.far, self.ap)
        return arrows, floor_lines(lines, self.cam, self.lp, self.far, occ)
