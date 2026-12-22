"""Detect a named stop on the short straight just after a camera-driven turn.

This module never generates a path, chooses a steering direction or advances a
stage. It returns a stop candidate only. Distances are metres, angles radians.
"""
from dataclasses import dataclass
import math

from amode_drive.geometry import apply, inverse, wrap


# A station alone is ambiguous. S12, for example, is also accessible via the
# long right-hand straight from tr_in, which must retain the normal handoff.
_SHORT = {
    'S6':  ('enter', 'turn_top_to_n'),
    'S9':  ('bend',  'br_in'),
    'S10': ('enter', 'turn_right_to_e'),
    'S12': ('merge', 'turn_e_to_right'),
}


@dataclass(frozen=True)
class NearExit:
    ahead_m: float
    lateral_m: float
    heading_deg: float
    ready: bool


def visual_stamp(s,road,lane,started):
    """Exposure time of real, longitudinal outlet paint, not a tracking command."""
    if lane and s.lane_t >= started and 0 <= s.t-s.lane_t < .30:
        return s.lane_t,'lane'
    inv = inverse(s.odom)
    if s.edge and s.edge_t >= started and 0 <= s.t-s.edge_t <= .30:
        xy = sorted(apply(inv,p) for p in s.edge)
        pts = [(x,y) for x,y in xy if .060 <= x <= .425 and abs(y) < .07]
        if len(pts) >= 4 and pts[-1][0]-pts[0][0] >= .10:
            span = pts[-1][0]-pts[0][0]
            if max(p[1] for p in pts)-min(p[1] for p in pts) <= .26*span:
                return s.edge_t,'edge'
    pose = road.get('pose')
    if not pose:
        return None
    angle = wrap(pose[2]-s.odom[2])
    for side in (-1,1):
        row = []
        for x,y,u,v in road.get('dashes',()):
            if abs(u*math.cos(angle)-v*math.sin(angle)) < .92:
                continue
            a,b = apply(inv,apply(pose,(x,y)))
            if .12 < a < .52 and .055 < b*side < .143:
                row.append((a,b))
        if len(row)>=2:
            row.sort()
            span = row[-1][0]-row[0][0]
            if span>=.066 and max(p[1] for p in row)-min(p[1] for p in row) <= .24*span:
                return road['ns']*1e-9,'dashes'
    return None


def short_exit(station, task, *, index, count, goal, pose, stage_yaw, travelled, released):
    """Return None unless the active final action has physically turned.

    'released' is Coordinator.released (a distance, which may be exactly 0).
    Calling this at a prior crossing, in park, or on an unpassed yield is inert.
    """
    if (index < 0 or index != count-1 or task is None
            or _SHORT.get(station) != (task.kind, task.lane)
            or (task.kind == 'merge' and (released is None or not math.isfinite(released)))):
        return None
    if (not pose or not goal or len(pose) != 3 or len(goal) != 3
            or not all(math.isfinite(v) for v in (*pose, *goal, stage_yaw, travelled))
            or travelled < .235):
        return None
    # Odom at stage entry includes some residual rotation from the previous
    # curve. Require clockwise progress AND agreement with the goal's axis.
    turn = math.remainder(stage_yaw-pose[2], math.tau)
    yaw = math.remainder(pose[2]-goal[2], math.tau)
    if not math.radians(65) <= turn <= math.radians(116) or abs(yaw) > math.radians(18):
        return None
    dx, dy = goal[0]-pose[0], goal[1]-pose[1]
    cs, sn = math.cos(goal[2]), math.sin(goal[2])
    ahead = dx*cs+dy*sn
    lateral = -dx*sn+dy*cs
    if not -.050 <= ahead <= .085 or abs(lateral) > .060:
        return None
    late = -.020 if station=='S10' else -.028
    ready = (late <= ahead <= .018 and abs(lateral) <= .043
             and abs(yaw) <= math.radians(12) and math.hypot(dx, dy) <= .048)
    return NearExit(ahead, lateral, math.degrees(yaw), ready)
