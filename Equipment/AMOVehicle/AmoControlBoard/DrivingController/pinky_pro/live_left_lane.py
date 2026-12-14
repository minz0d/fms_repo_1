"""Current-frame ground paint evidence for the supervised straight trial."""

from math import atan, isfinite

import cv2
import numpy as np
from geometry import Source, find_boundary
from yellow_terminal import YellowTerminal


class LiveLeftLane:
    """Report paint geometry. Obstacle/course clearance is a separate input."""

    def __init__(
        self,
        projector,
        lane_width_m,
        *,
        geometry='unknown',
        range_margin_m=0.0,
        max_forward_m=0.51,
    ):
        if not isfinite(range_margin_m) or not 0 <= range_margin_m <= 0.08:
            raise ValueError('Invalid forward range margin')
        if not isfinite(max_forward_m) or not 0.25 <= max_forward_m <= 0.51:
            raise ValueError('Invalid forward observation limit')
        self.projection = projector
        self.width = lane_width_m
        self.geometry = geometry if projector is not None else 'unknown'
        self.margin = range_margin_m
        self.limit = max_forward_m
        self.yellow = YellowTerminal(projector, lane_width_m)

    def observe(self, frame):
        result = dict(
            geometry=self.geometry,
            left_pixels=[],
            right_pixels=[],
            left_y_m=None,
            left_heading_rad=None,
            front_state='UNKNOWN',
            front_distance_m=None,
            reason='CAMERA_SHAPE_MISMATCH',
            observed_width_m=None,
            right_y_m=None,
            right_bend_candidate_m=None,
        )
        size = self.projection.size
        if frame.shape != (size[1], size[0], 3) or frame.dtype != np.uint8:
            return result
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        yellow_mask = cv2.inRange(hsv, (17, 57, 105), (45, 255, 255))
        cloud = self._ground_pixels(yellow_mask)
        left = self._observed_boundary(cloud, self.width / 2, 0.21)
        # The right boundary is supplementary evidence, not a source of steering.
        right = self._observed_boundary(cloud, -self.width / 2, 0.24)
        result['left_pixels'] = self._image_points(left)
        result['right_pixels'] = self._image_points(right)
        detected = self.yellow.inspect(frame, left)
        result.update(
            left_y_m=detected.left_y_m,
            left_heading_rad=detected.left_heading_rad,
            reason=detected.reason,
        )
        if detected.left_y_m is None:
            return result

        slope = np.tan(detected.left_heading_rad)
        offset = detected.left_y_m - 0.16 * slope
        valid_right = right[(right[:, 0] >= 0.11) & (right[:, 0] <= 0.30)]
        paired_near = len(valid_right) >= 4 and np.ptp(valid_right[:, 0]) >= 0.045
        if paired_near:
            widths = valid_right[:, 0] * slope + offset - valid_right[:, 1]
            result['observed_width_m'] = float(np.median(widths))
        result['right_y_m'] = (
            float(detected.left_y_m - result['observed_width_m'])
            if paired_near
            else None
        )
        if paired_near and not 0.14 <= result['observed_width_m'] <= 0.30:
            result['reason'] = 'INCONSISTENT_LANE_WIDTH'
            return result
        right_bend = self._right_bend(right, slope, offset) if paired_near else None
        result['right_bend_candidate_m'] = right_bend
        if detected.state == 'TERMINAL':
            if detected.distance_m <= self.limit:
                result['front_state'] = 'TERMINAL'
                result['front_distance_m'] = max(0.0, detected.distance_m - self.margin)
            else:
                result['front_state'] = 'CANDIDATE'
                result['reason'] = f'{detected.reason}_OUTSIDE_CHECKED_RANGE'
        elif detected.state == 'CLEAR':
            verified = min(detected.distance_m, self.limit)
            # A right opening widens the lane while the left reference stays
            # straight. An inward branch can intersect the planned path.
            if right_bend is not None and right_bend <= verified:
                result['front_state'] = 'CANDIDATE'
                result['reason'] = 'RIGHT_BOUNDARY_BRANCH_UNVERIFIED'
            else:
                result['front_state'] = 'CLEAR'
                result['front_distance_m'] = max(0.0, verified - self.margin)
        return result

    def _ground_pixels(self, mask):
        rows, columns = np.nonzero(mask[::2, ::2])
        size = self.projection.size
        keep = rows >= (size[1] * 0.36 / 2)
        return self.projection.project(
            2 * np.column_stack((columns[keep], rows[keep]))
        )[0]

    @staticmethod
    def _observed_boundary(cloud, seed, max_start):
        boundary = find_boundary(cloud, seed, smooth=False, max_start=max_start)
        points = boundary.points[boundary.sources == Source.OBSERVED]
        if len(points) < 3:
            return points
        # V6's control polyline sampling can undersample the short near ROI.
        # Recover only matching real pixels, never interpolated evidence.
        observed = []
        for station in np.arange(points[0, 0], points[-1, 0] + 0.003, 0.007):
            lateral = np.interp(station, points[:, 0], points[:, 1])
            sample = cloud[
                (abs(cloud[:, 0] - station) <= 0.0035)
                & (abs(cloud[:, 1] - lateral) <= 0.014)
            ]
            if len(sample) >= 2:
                observed.append(np.median(sample, axis=0))
        return np.asarray(observed).reshape(-1, 2)

    def _image_points(self, ground):
        points = self.projection.pixels(ground) if len(ground) else np.empty((0, 2))
        return points[np.isfinite(points).all(axis=1)].round().astype(int).tolist()

    def _right_bend(self, right, slope, offset):
        if len(right) < 6:
            return None
        forward, lateral = right.T
        deviation = lateral - (forward * slope + offset - self.width)
        for pos in range(len(right) - 7):
            stations = forward[pos : pos + 8]
            differences = deviation[pos : pos + 8]
            if stations[0] < 0.20 or not 0.040 <= np.ptp(stations) <= 0.12:
                continue
            gradient = float(np.polyfit(stations, lateral[pos : pos + 8], 1)[0])
            if (
                float(np.median(differences)) >= 0.024
                and abs(atan(gradient) - atan(slope)) >= 0.16
            ):
                return max(0.08, float(stations[0]) - 0.025)
        return None
