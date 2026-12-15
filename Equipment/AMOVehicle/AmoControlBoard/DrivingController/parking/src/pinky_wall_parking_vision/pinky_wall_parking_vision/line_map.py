"""src/pinky_wall_parking_vision/pinky_wall_parking_vision/line_map.py

여러 장의 칸 선을 바닥 지도에 쌓기 + 차선 쪽 선으로 자세 보정

역할: 차선을 따라 가며 찍은 영상들을 지도 좌표 (= 첫 장의 odom) 격자에 쌓아, 한 장으로는 안 보이는 변 (앞 나눔 선,
      연석 선 조각) 을 이어 칸을 찾는다. ROS 미사용.
방법: docs/line_map.md 참고. shot_lines = 마지막 한 장만의 선 (믿을 거리 안, 지도 좌표, 쌓지 않음: 직각
      주차 중 가까이서 다시 재기)
실행: 라이브러리 (runs/line_map_eval.py, test_line_map 에서 호출)
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import math  # 각도
from dataclasses import replace  # 파라미터 일부 바꾸기

# --- 외부 라이브러리 ---------------------------------------------------------------
import cv2  # 격자 변환
import numpy as np  # 배열

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_vision.camera_model import (
    Camera,  # 카메라 모델
    load_camera,  # 로봇별 카메라 파일
)
from pinky_wall_parking_vision.line_extract import (
    ExtractParams,  # 선 뽑기 파라미터
    line_top,  # 선 칸 마스크
)
from pinky_wall_parking_vision.line_fit import (
    fit_lines,  # 직선 맞춤
    lines_ahead,  # 한 장의 선 (지도 좌표)
)
from pinky_wall_parking_vision.line_slot import (
    LineParams,  # 검출 파라미터
    find_slots,  # 칸 조건
    occluder_mask,  # 이웃 차 영역
    top_view,  # 바닥 역투영
)
from pinky_wall_parking_vision.map_math import (
    MapParams,
    align,
    compose,
    corrected,
    grid_affine,
    lane_of,
)


class LineMap:
    """Evidence grid of slot lines in the map frame, built from images and odometry
    poses.
    """

    def __init__(self, cam=None, lp=None, mp=None, xp=None, sure=None, extract=None):
        self.cam, self.lp, self.mp = (
            cam or Camera(),
            lp or LineParams(),
            mp or MapParams(),
        )
        self.sure = self.lp.far if sure is None else sure  # 믿을 거리 (m, 앞으로)
        self.xp = xp or ExtractParams()  # 선 뽑기 (대비 / 색)
        self.extract = extract or line_top  # 선 칸 고르기 (룰, 또는 line_model)
        x0, x1, y0, y1 = self.mp.bounds
        self.size = (
            int(round((x1 - x0) / self.lp.res)) + 1,
            int(round((y1 - y0) / self.lp.res)) + 1,
        )
        self.hit = np.zeros(self.size[::-1], np.uint16)  # 선으로 보인 횟수
        self.seen = np.zeros(self.size[::-1], np.uint16)  # 보인 횟수
        self.hit_s, self.seen_s = (
            self.hit.copy(),
            self.seen.copy(),
        )  # 믿을 거리 안에서 본 것만
        self.corr = (0.0, 0.0, 0.0)  # 지도 <- odom 보정
        self.ref, self.refs = None, []  # 지도 기준 차선 쪽 선
        self.shot = None  # 마지막 장 (지도 자세, 선 칸 마스크) = shot_lines

    @classmethod
    def with_camera(cls, path, px_tol=None, **kw):
        """Return a LineMap using the robot camera file at path ('' = simulator camera),
        ground up to px_tol per row.
        """
        cam = load_camera(path)
        if px_tol:  # 먼 바닥 빼기 (한 줄 > px_tol)
            lp = kw.pop('lp', None) or LineParams()
            kw['lp'] = replace(lp, far=cam.depth_range(px_tol, lp.near, lp.far))
            kw['sure'] = cam.sure_range(
                px_tol, lp.near, kw['lp'].far
            )  # 잰 오차 <= px_tol 인 거리
        return cls(cam=cam, **kw)

    def lane(self, lines, pose):
        """Return the lane-side line (map frame) seen in this image, or None (longest
        fitted line near the ref).
        """
        return lane_of(lines, pose, self.ref)

    def correct(self, obs, odom):
        """Update the odom -> map correction from a lane-line observation made at pose
        corr o odom.
        """
        self.corr = corrected(self.corr, self.ref, obs, odom, self.mp)

    def add(self, rgb, odom, boxes=None):
        """Add one image taken at odom pose (x, y, yaw); return the corrected map
        pose.
        """
        lp, cam = self.lp, self.cam
        occ = occluder_mask(boxes or [], cam, lp)
        # 선, 보인 영역
        top = self.extract(rgb, occ, cam, lp, self.xp)
        vis = top_view(255 - occ, cam, lp)
        lines = fit_lines(top, lp)
        obs = self.lane(lines, compose(self.corr, odom))
        if obs is not None and self.ref is None:
            self.refs.append(obs)
            if len(self.refs) >= self.mp.ref_frames:
                self.ref = tuple(
                    np.mean([align(r, self.refs[0]) for r in self.refs], axis=0)
                )
        elif obs is not None and self.mp.correct:
            self.correct(obs, odom)
        pose = compose(self.corr, odom)
        self.shot = (pose, top)
        m = grid_affine(pose, lp, self.mp.bounds)  # 로봇 격자 -> 지도 격자
        near = int(self.sure / lp.res) + 1  # 믿을 거리 안의 열 수
        for hit, seen, n in (
            (self.hit, self.seen, top.shape[1]),
            (self.hit_s, self.seen_s, near),
        ):
            hit += cv2.warpAffine(top[:, :n], m, self.size, flags=cv2.INTER_NEAREST) > 0
            seen += (
                cv2.warpAffine(vis[:, :n], m, self.size, flags=cv2.INTER_NEAREST) > 0
            )
        return pose

    def evidence(self, sure=False):
        """Return the uint8 mask of map cells judged as line (sure: counting only views
        within the sure range).
        """
        hit, seen = (self.hit_s, self.seen_s) if sure else (self.hit, self.seen)
        ok = (seen >= self.mp.min_seen) & (
            hit >= self.mp.min_ratio * np.maximum(seen, 1)
        )
        return ok.astype(np.uint8) * 255

    def clear_ahead(self, p, e, dist):
        """Return True if the floor from map point p along unit e for dist (m) was seen
        (>= min_seen) with no line.
        """
        return self.look_ahead(p, e, dist) == 'clear'

    def look_ahead(self, p, e, dist):
        """Return what the map knows of the floor from map point p along unit e for
        dist (m): 'line' (a seen cell is line), 'clear' (all seen, no line) or 'unseen'.
        """
        k = (
            np.arange(1, int(round(dist / self.lp.res)) + 1) * self.lp.res
        )  # 선 끝 다음 칸부터
        x0, _, y0, _ = self.mp.bounds
        col = np.round((p[0] + e[0] * k - x0) / self.lp.res).astype(int)
        row = np.round((p[1] + e[1] * k - y0) / self.lp.res).astype(int)
        if not (
            len(k)
            and col.min() >= 0
            and row.min() >= 0
            and col.max() < self.size[0]
            and row.max() < self.size[1]
        ):
            return 'unseen'  # 지도 밖 = 못 봄
        seen, hit = self.seen[row, col], self.hit[row, col]
        ok = seen >= self.mp.min_seen  # 충분히 본 칸
        if np.any(ok & (hit >= self.mp.min_ratio * seen)):
            return 'line'
        return 'clear' if np.all(ok) else 'unseen'

    def lines(self, sure=False):
        """Return merged map-frame lines as (theta, d, s0, s1) (sure: from what was seen
        within the sure range).
        """
        off = np.array(
            [self.mp.bounds[0], self.mp.bounds[2] + self.lp.side]
        )  # 격자 원점 차이
        out = []
        for th, d, s0, s1 in fit_lines(self.evidence(sure), self.lp):
            n = np.array([-math.sin(th), math.cos(th)])
            e = np.array([math.cos(th), math.sin(th)])
            out.append((th, d + n @ off, s0 + e @ off, s1 + e @ off))
        return out

    def shot_lines(self):
        """Return the lines of the last image alone within the sure range, map frame:
        [((theta, d, s0, s1), ahead)] (line_fit.lines_ahead, nothing merged).
        """
        return [] if self.shot is None else lines_ahead(*self.shot, self.sure, self.lp)

    def slots(self):
        """Return SlotRect candidates in the map frame."""
        return find_slots(self.lines(), self.lp)
