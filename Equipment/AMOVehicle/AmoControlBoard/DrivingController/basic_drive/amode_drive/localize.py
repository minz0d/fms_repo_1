"""Where the odometry frame sits on the map, kept honest by the lane lines.

The map-to-odom transform starts from a known start pose (or from AMCL's TF).
Odometry drifts, so while the camera sees the lane the transform is nudged
until the observed lane centre lies on the planned lane centre: sideways and in
heading. Along the lane a straight line tells nothing, but where the lane bends
the observed shape fits the map at one place only; that fit corrects the
distance travelled (map matching).
"""

from __future__ import annotations

import math
import statistics
from dataclasses import dataclass

from amode_drive.geometry import (
    Point,
    Polyline,
    Pose,
    apply_all,
    compose,
    inverse,
    wrap,
)


@dataclass(slots=True)
class LocalizerConfig:
    gain: float = 0.12  # Share of the sideways error removed per lane frame.
    yaw_gain: float = 0.06
    accept_m: float = 0.07  # Larger sideways errors are not trusted.
    min_span_m: float = 0.06  # Shortest lane piece used for heading.
    yaw_accept: float = 0.26  # rad; larger heading errors are not trusted.
    along_gain: float = 0.15
    along_reach_m: float = 0.12  # Largest along-lane shift tried.
    # Along shifts correct odometry scale, a few percent of the travel: more
    # than this share of the odometry travel since the last shift is a bad fit
    # (a heading error in a bend), which would otherwise drag the estimate
    # back as fast as the robot drives and freeze it.
    along_share: float = 0.15
    along_min_cost: float = 0.005  # Along/sideways leverage per point.


class Localizer:
    def __init__(self, config: LocalizerConfig | None = None) -> None:
        self.config = config or LocalizerConfig()
        self.map_from_odom: Pose | None = None
        self.source = 'none'  # none, start, tf
        self.last_error = 0.0
        self.last_shift = 0.0
        self._travel_since_shift = 0.0
        self._last_odom_xy: tuple[float, float] | None = None

    @property
    def ready(self) -> bool:
        return self.map_from_odom is not None

    def anchor(self, map_pose: Pose, odom_pose: Pose) -> None:
        """The robot stands at map_pose while odometry reads odom_pose."""
        self.map_from_odom = compose(map_pose, inverse(odom_pose))
        self.source = 'start'

    def set_tf(self, map_from_odom: Pose) -> None:
        self.map_from_odom = map_from_odom
        self.source = 'tf'

    def to_map(self, odom_pose: Pose) -> Pose:
        return compose(self.map_from_odom, odom_pose)

    def to_odom(self, pts: list[Point]) -> list[Point]:
        return apply_all(inverse(self.map_from_odom), pts)

    def rotate_about(self, c: Point, a: float) -> None:
        """Turn the map estimate by a (rad) about map point c."""
        co, si = math.cos(a), math.sin(a)
        delta = (c[0] - (co * c[0] - si * c[1]), c[1] - (si * c[0] + co * c[1]), a)
        self.map_from_odom = compose(delta, self.map_from_odom)

    def travelled(self, odom: Pose) -> None:
        """Account odometry travel, the budget for along-lane shifts."""
        xy = (odom[0], odom[1])
        if self._last_odom_xy is not None:
            self._travel_since_shift += math.dist(xy, self._last_odom_xy)
        self._last_odom_xy = xy

    def correct(
        self, lane_odom: list[Point], path: Polyline, d: float, robot: Pose
    ) -> bool:
        """Nudge the transform with an observed lane centre; False if rejected."""
        cfg = self.config
        if len(lane_odom) < 2:
            return False
        self._along(lane_odom, path, d)
        pts = apply_all(self.map_from_odom, lane_odom)
        proj = [path.project(p, d - 0.15, d + 0.6) for p in pts]
        err = statistics.median(off for _, off in proj)
        self.last_error = err
        if abs(err) > cfg.accept_m:
            return False
        a = 0.0
        straight = path.curvature(proj[0][0] - 0.05, proj[-1][0] + 0.05) < 0.6
        if straight and math.dist(pts[0], pts[-1]) >= cfg.min_span_m:
            seen = math.atan2(pts[-1][1] - pts[0][1], pts[-1][0] - pts[0][0])
            s_mid = (proj[0][0] + proj[-1][0]) / 2
            ref = math.atan2(
                path.at(proj[-1][0])[1] - path.at(proj[0][0])[1],
                path.at(proj[-1][0])[0] - path.at(proj[0][0])[0],
            )
            if proj[-1][0] - proj[0][0] < cfg.min_span_m / 2:
                ref = path.at(s_mid)[2]
            if abs(wrap(seen - ref)) > cfg.yaw_accept:
                return False
            a = -cfg.yaw_gain * wrap(seen - ref)
        nx, ny = -math.sin(path.at(proj[0][0])[2]), math.cos(path.at(proj[0][0])[2])
        cx, cy = robot[0], robot[1]
        c, s = math.cos(a), math.sin(a)
        delta = (
            cx - (c * cx - s * cy) - cfg.gain * err * nx,
            cy - (s * cx + c * cy) - cfg.gain * err * ny,
            a,
        )
        self.map_from_odom = compose(delta, self.map_from_odom)
        return True

    def _along(self, lane_odom: list[Point], path: Polyline, d: float) -> None:
        """Shift along the lane where the lane shape fits the map best.

        Odometry scale errors move the estimate, they do not turn it. A shift
        along and across the lane is fitted together (Gauss-Newton); the along
        part is used only where the lane bends enough to show it.
        """
        cfg = self.config
        pts = apply_all(self.map_from_odom, lane_odom)
        yaw = path.at(d)[2]
        t, n = (math.cos(yaw), math.sin(yaw)), (-math.sin(yaw), math.cos(yaw))
        a = b = 0.0
        eps = 0.005

        def offsets(a: float, b: float) -> list[float]:
            dx, dy = a * t[0] + b * n[0], a * t[1] + b * n[1]
            return [path.project((x + dx, y + dy), d - 0.3, d + 0.6)[1] for x, y in pts]

        for _ in range(2):
            r = offsets(a, b)
            ja = [(q - p) / eps for p, q in zip(r, offsets(a + eps, b), strict=True)]
            jb = [(q - p) / eps for p, q in zip(r, offsets(a, b + eps), strict=True)]
            aa = sum(x * x for x in ja)
            bb = sum(x * x for x in jb) or 1e-9
            ab = sum(x * y for x, y in zip(ja, jb, strict=True))
            ra = sum(x * y for x, y in zip(ja, r, strict=True))
            rb = sum(x * y for x, y in zip(jb, r, strict=True))
            det = aa * bb - ab * ab
            if (aa - ab * ab / bb) / len(pts) < cfg.along_min_cost:
                return  # The lane is (nearly) straight here: nothing to learn.
            a -= (bb * ra - ab * rb) / det
            b -= (aa * rb - ab * ra) / det
            if abs(a) > cfg.along_reach_m:
                return
        shift = cfg.along_gain * a
        budget = cfg.along_share * self._travel_since_shift
        if abs(shift) > budget:
            shift = math.copysign(budget, shift)
        self._travel_since_shift = 0.0
        self.map_from_odom = compose(
            (shift * t[0], shift * t[1], 0.0), self.map_from_odom
        )
        self.last_shift = shift
