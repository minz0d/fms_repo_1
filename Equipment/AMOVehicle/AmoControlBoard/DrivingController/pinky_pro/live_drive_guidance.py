"""Vehicle-side left boundary guidance for a straight course."""

import math

from settings import (
    ACCEL_MPS2,
    DECEL_MPS2,
    LANE_WIDTH_M,
    LIMITS,
    MAX_AGE_NS,
    MAX_SPEED_MPS,
    braking_distance,
    speed_cap,
)
from settings import NOSE_M as NOSE_OFFSET_M

LATERAL_HALF_BODY_M = 0.060
PAINT_HALF_WIDTH_M = 0.005
LATERAL_RESERVE_M = 0.010
TARGET_LEFT_M = LANE_WIDTH_M / 2
LOOKAHEAD_M = 0.16
VISION_LEASE_S = MAX_AGE_NS / 1e9
VISUAL_TERMINAL_BUFFER_M = 0.040
OBSERVED_ROAD_BUFFER_M = 0.10


def geometry_issue(lane):
    if lane is None:
        return 'LEFT_YELLOW_NOT_OBSERVED'
    lateral = lane.get('left_y_m')
    heading = lane.get('left_heading_rad')
    front = lane.get('front_distance_m')
    if not all(
        isinstance(value, (int, float)) and math.isfinite(value)
        for value in (lateral, heading, front)
    ):
        return lane.get('reason') or 'METRIC_VISION_UNAVAILABLE'
    if not abs(heading) <= 0.22 or not 0.07 <= lateral <= 0.145:
        return 'LEFT_YELLOW_OUTSIDE_STRAIGHT_ENVELOPE'
    closest = lateral + min(0.0, (NOSE_OFFSET_M - LOOKAHEAD_M) * math.tan(heading))
    if closest <= LATERAL_HALF_BODY_M + PAINT_HALF_WIDTH_M + LATERAL_RESERVE_M:
        return 'LEFT_YELLOW_CROSSING_RISK'
    if lane.get('front_state') not in ('CLEAR', 'TERMINAL'):
        return lane.get('reason') or 'NO_POSITIVE_FRONT_VISION'
    buffer = (
        VISUAL_TERMINAL_BUFFER_M
        if lane['front_state'] == 'TERMINAL'
        else OBSERVED_ROAD_BUFFER_M
    )
    if front <= NOSE_OFFSET_M + buffer:
        return (
            'FRONT_YELLOW_TERMINAL'
            if lane['front_state'] == 'TERMINAL'
            else 'OBSERVED_STRAIGHT_SPAN_END'
        )
    return None


class Guidance:
    def __init__(self, speed_cap_mps=MAX_SPEED_MPS):
        self.last_control = None
        self.command_v = 0.0
        self.terminal_station = None
        self.speed_cap_mps = speed_cap_mps

    def step(
        self, now, lane, received, speed_mps, station_m, yaw_rad, imu_yaw_delta, limit
    ):
        if issue := geometry_issue(lane):
            return 0.0, 0.0, issue
        elapsed = now - received
        if not 0 <= elapsed <= VISION_LEASE_S:
            return 0.0, 0.0, 'VISION_LEASE_LOST'
        front = lane['front_distance_m'] - max(speed_mps, self.command_v) * elapsed
        if lane['front_state'] == 'TERMINAL':
            terminal = station_m + front
            self.terminal_station = (
                terminal
                if self.terminal_station is None
                else min(terminal, self.terminal_station)
            )
        if self.terminal_station is not None:
            front = min(front, self.terminal_station - station_m)
        buffer = (
            VISUAL_TERMINAL_BUFFER_M
            if self.terminal_station is not None
            else OBSERVED_ROAD_BUFFER_M
        )
        velocity = max(0.0, speed_mps, self.command_v)
        stopping = braking_distance(velocity)
        if front - NOSE_OFFSET_M - buffer <= stopping:
            return (
                0.0,
                0.0,
                'FRONT_YELLOW_TERMINAL'
                if self.terminal_station is not None
                else 'OBSERVED_STRAIGHT_SPAN_END',
            )
        left_y = lane['left_y_m']
        line_heading = lane['left_heading_rad']
        geometric_yaw = 2.7 * (left_y - TARGET_LEFT_M) + 0.46 * line_heading
        ego_heading = yaw_rad
        if imu_yaw_delta is not None and abs(imu_yaw_delta - yaw_rad) <= 0.06:
            ego_heading = 0.75 * yaw_rad + 0.25 * imu_yaw_delta
        correction = geometric_yaw - 0.09 * ego_heading
        yaw_cap = min(0.15, max(0.035, 0.55 * velocity / LOOKAHEAD_M))
        yaw = max(-yaw_cap, min(yaw_cap, correction))
        lateral_min = (
            left_y - max(0.0, 0.10 * math.tan(line_heading)) - max(0.0, yaw) * 0.02
        )
        if lateral_min <= LATERAL_HALF_BODY_M + PAINT_HALF_WIDTH_M + LATERAL_RESERVE_M:
            return 0.0, 0.0, 'PREDICTED_LEFT_YELLOW_CROSSING'
        dt = (
            0.05
            if self.last_control is None
            else min(0.09, max(0.01, now - self.last_control))
        )
        self.last_control = now
        target = min(self.speed_cap_mps, LIMITS[limit])
        if elapsed > 0.30:
            target = min(target, 0.03)
            yaw = 0.0
        remaining = max(0.0, front - NOSE_OFFSET_M - buffer)
        approach = speed_cap(remaining, velocity)
        target = min(target, approach)
        self.command_v = min(
            self.command_v + ACCEL_MPS2 * dt,
            max(self.command_v - DECEL_MPS2 * dt, target),
        )
        if self.command_v < 0.003:
            return 0.0, 0.0, 'FRONT_APPROACH_STOP'
        return min(self.command_v, target), yaw, None
