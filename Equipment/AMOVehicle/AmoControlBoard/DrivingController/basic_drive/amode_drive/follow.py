"""Speed limits along the path and a pure pursuit steering law.

Units are metres, seconds and radians. Defaults follow the Pinky lab limits
of the vision team (wheel speed, yaw rate) with a gentler lateral acceleration
than the map speed alone would allow.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

from amode_drive.geometry import Polyline


@dataclass(slots=True)
class Limits:
    v_max: float = 0.10  # Never faster, whatever the zone says.
    accel: float = 0.12
    brake: float = 0.10  # Planned braking for lines, zones and vehicles.
    hard_brake: float = 0.25  # Used only to decide whether a yellow can stop.
    lateral: float = 0.012  # v^2 * curvature.
    yaw_rate: float = 0.68
    creep: float = 0.015  # Slowest useful speed while closing on a target.
    half_length: float = 0.073  # Base origin to front bumper.
    line_gap: float = 0.01  # Front bumper to stop line when stopped.
    follow_gap: float = 0.10  # Bumper to bumper when stopped behind a vehicle.
    pass_gap: float = 0.28  # Behind a slow vehicle that may be overtaken.
    k_offset: float = 100.0  # 1/m^2, sideways error gain (per metre driven).
    k_heading: float = 18.0  # 1/m, heading error gain.
    preview_s: float = 0.15  # Curvature looked up this far ahead (delays).
    look_min: float = 0.12
    look_gain: float = 0.8  # Lookahead seconds.
    look_max: float = 0.22


def stop_cap(limits: Limits, room: float) -> float:
    """Highest speed that can still stop within `room` metres."""
    if room <= 0.004:
        return 0.0
    return max(math.sqrt(2 * limits.brake * room), limits.creep)


def approach_cap(limits: Limits, room: float, v_then: float) -> float:
    """Highest speed that can slow to v_then within `room` metres."""
    return math.sqrt(v_then * v_then + 2 * limits.brake * max(room, 0.0))


def curve_cap(limits: Limits, path: Polyline, d: float, v: float) -> float:
    reach = 0.12 + v * v / (2 * limits.brake)
    k = path.curvature(max(d - 0.02, 0.0), d + reach)
    return limits.v_max if k < 1e-6 else math.sqrt(limits.lateral / k)


def ramp(limits: Limits, v_now: float, v_want: float, dt: float) -> float:
    if v_want >= v_now:
        return min(v_want, v_now + limits.accel * dt)
    return max(v_want, v_now - 2.5 * limits.brake * dt)


def pursue(limits: Limits, path: Polyline, v: float) -> tuple[float, float]:
    """(v, yaw rate) towards the lookahead point of a base frame path."""
    s0, _ = path.project((0.0, 0.0), -0.3, 0.4)
    look = min(max(limits.look_min, limits.look_gain * v), limits.look_max)
    x, y, _ = path.at(s0 + look)
    dist2 = x * x + y * y
    if dist2 < 1e-6:
        return 0.0, 0.0
    k = 2 * y / dist2
    w = v * k
    if abs(w) > limits.yaw_rate:
        w = math.copysign(limits.yaw_rate, w)
        v = limits.yaw_rate / abs(k)
    return v, w


def track(limits: Limits, path: Polyline, v: float, bend: float) -> tuple[float, float]:
    """(v, yaw rate) holding a base frame path, with the path curvature `bend`.

    Lateral error e and heading error follow e'' + k_h e' + k_o e = 0 per metre
    driven, so the response is the same at every speed.
    """
    s0, e = path.project((0.0, 0.0), -0.3, 0.4)
    yaw = path.at(s0)[2]
    w = v * (bend + limits.k_heading * math.sin(yaw) - limits.k_offset * e)
    if abs(w) > limits.yaw_rate:
        w = math.copysign(limits.yaw_rate, w)
        k = abs(bend) + 1e-6
        v = min(v, limits.yaw_rate / k)
    return v, w
