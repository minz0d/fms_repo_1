"""Find a yellow end bar or left turn in a calibrated forward corridor."""

from dataclasses import dataclass
from math import atan, isfinite
from typing import Protocol

import cv2
import numpy as np


class Projection(Protocol):
    """Ground points are metres forward and left from the axle midpoint."""

    size: tuple[int, int]

    def pixels(self, xy: np.ndarray) -> np.ndarray: ...


@dataclass(frozen=True)
class YellowEvidence:
    """Only a surveyed projector can supply the metric range."""

    state: str = 'UNKNOWN'
    distance_m: float | None = None
    reason: str = ''
    left_y_m: float | None = None
    left_heading_rad: float | None = None


class YellowTerminal:
    """Use observed left paint for course geometry and the lane interior for a bar."""

    cell_m = 0.005
    stations = np.arange(0.08, 0.516, cell_m)
    lateral = np.arange(-0.27, 0.271, cell_m)

    def __init__(self, projector: Projection, measured_width_m: float = 0.19) -> None:
        if not isfinite(measured_width_m) or not 0.14 <= measured_width_m <= 0.3:
            raise ValueError(
                'A measured lane width between 0.14 and 0.30 m is required'
            )
        self.width_m = measured_width_m
        self.size = projector.size
        x, y = np.meshgrid(self.stations, self.lateral, indexing='ij')
        uv = projector.pixels(np.column_stack((x.ravel(), y.ravel())))
        grid = uv.reshape((*x.shape, 2))
        width, height = self.size
        self.visible = (
            np.isfinite(grid).all(axis=2)
            & (grid[:, :, 0] >= 2)
            & (grid[:, :, 0] <= width - 3)
            & (grid[:, :, 1] >= 2)
            & (grid[:, :, 1] <= height - 3)
        )
        self.remap = np.where(self.visible[:, :, None], grid, -1).astype(np.float32)

    def inspect(self, frame: np.ndarray, observed_left: np.ndarray) -> YellowEvidence:
        if frame.shape != (self.size[1], self.size[0], 3):
            return YellowEvidence(reason='CAMERA_SHAPE_MISMATCH')
        left = np.asarray(observed_left, dtype=float).reshape(-1, 2)
        left = left[np.isfinite(left).all(axis=1)]
        left = left[(0.08 <= left[:, 0]) & (left[:, 0] <= 0.52)]
        if len(left) < 8:
            return YellowEvidence(reason='LEFT_PAINT_MISSING')
        left = left[np.argsort(left[:, 0])]
        near = left[(0.10 <= left[:, 0]) & (left[:, 0] <= 0.325)]
        if len(near) < 6 or np.ptp(near[:, 0]) < 0.09:
            return YellowEvidence(reason='LEFT_NEAR_RANGE_INSUFFICIENT')
        slope, offset = np.polyfit(near[:, 0], near[:, 1], 1)
        error = np.abs(near[:, 1] - (near[:, 0] * slope + offset))
        if np.median(error) > 0.008 or np.max(error) > 0.026:
            return YellowEvidence(reason='LEFT_NEAR_PAINT_INCONSISTENT')
        left_y = float(slope * 0.16 + offset)
        heading = atan(slope)
        if not 0.053 <= left_y <= self.width_m - 0.053 or abs(heading) > 0.31:
            return YellowEvidence(reason='OUTSIDE_STRAIGHT_ALIGNMENT')

        centers = self.stations * slope + offset - self.width_m / 2
        distance_until = self._observed_span(left, centers)
        bar_distance = self._yellow_bar(frame, centers)
        turn_distance = self._left_bend(left, slope, offset)
        ends = [
            (d, marker)
            for d, marker in (
                (bar_distance, 'FRONT_YELLOW_BAR'),
                (turn_distance, 'LEFT_YELLOW_BEND'),
            )
            if d is not None
        ]
        if ends:
            distance, marker = min(ends)
            return YellowEvidence('TERMINAL', distance, marker, left_y, heading)
        if distance_until < 0.185:
            return YellowEvidence(
                reason='AHEAD_RANGE_UNVERIFIED',
                left_y_m=left_y,
                left_heading_rad=heading,
            )
        return YellowEvidence(
            'CLEAR', distance_until, 'OBSERVED_STRAIGHT', left_y, heading
        )

    def _observed_span(self, left, centers) -> float:
        interior = (
            np.abs(self.lateral[None, :] - centers[:, None]) <= self.width_m * 0.38
        )
        visible = (
            np.sum(self.visible & interior, axis=1) >= np.sum(interior, axis=1) * 0.95
        )
        points_ahead = left[left[:, 0] >= 0.10, 0]
        first_gap = np.flatnonzero(np.diff(points_ahead) > 0.062)
        last_paint = (
            float(points_ahead[first_gap[0]])
            if len(first_gap)
            else float(points_ahead[-1])
        )
        cut = np.flatnonzero((self.stations >= points_ahead[0]) & ~visible)
        last_image = (
            float(self.stations[cut[0]] - self.cell_m)
            if len(cut)
            else float(self.stations[-1])
        )
        return max(0.0, min(last_paint, last_image))

    def _yellow_bar(self, frame, centers) -> float | None:
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(hsv, (17, 57, 105), (45, 255, 255))
        bird = cv2.remap(mask, self.remap, None, cv2.INTER_NEAREST)
        interior = (
            np.abs(self.lateral[None, :] - centers[:, None]) <= self.width_m * 0.37
        )
        bird[~(interior & self.visible)] = 0
        bird = cv2.morphologyEx(bird, cv2.MORPH_CLOSE, np.ones((2, 3), dtype=np.uint8))
        min_pixels = round(self.width_m * 0.56 / self.cell_m)
        segments = cv2.HoughLinesP(
            bird,
            1,
            np.pi / 180,
            threshold=min_pixels - 2,
            minLineLength=min_pixels,
            maxLineGap=3,
        )
        if segments is None:
            return None
        bars = []
        for c1, r1, c2, r2 in segments.reshape(-1, 4):
            span = abs(c1 - c2)
            if span < min_pixels or abs(r1 - r2) > 0.31 * span:
                continue
            center_y = centers[(r1 + r2) // 2]
            end_y = sorted((self.lateral[c1], self.lateral[c2]))
            if not end_y[0] <= center_y - 0.021 < center_y + 0.021 <= end_y[1]:
                continue
            bars.append(float(self.stations[min(r1, r2)]))
        return min(bars) if bars else None

    @staticmethod
    def _left_bend(left, slope, offset) -> float | None:
        far = left[left[:, 0] >= 0.235]
        if len(far) < 6:
            return None
        residual = far[:, 1] - (far[:, 0] * slope + offset)
        for i in range(len(far) - 5):
            section = far[i : i + 6]
            change = residual[i : i + 6]
            span = float(np.ptp(section[:, 0]))
            if not 0.034 <= span <= 0.115:
                continue
            delta = float(np.median(change))
            gradient = float(np.polyfit(section[:, 0], section[:, 1], 1)[0])
            if abs(delta) >= 0.022 and abs(atan(gradient) - atan(slope)) >= 0.16:
                # A measurable offset appears after the start of the turn.
                # Back-project the local curvature to the near straight tangent.
                change_rate = gradient - slope
                high = float(section[0, 0])
                early = high - 0.07
                if delta * change_rate > 0:
                    early = float(np.median(section[:, 0])) - 2.0 * delta / change_rate
                return max(0.08, min(high, early) - 0.025)
        return None
