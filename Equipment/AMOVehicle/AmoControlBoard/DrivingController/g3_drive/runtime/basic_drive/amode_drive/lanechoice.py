"""Which seen lane centre to follow: the vision stack's or the edge line's.

The vision stack needs both lines. In a tight corner it first loses the lane,
then pairs the outer line with the board's edge and reports a centre outside
the road. The edge line guess (outer line seen above dark road, shifted half
a lane) holds through the corner. Rule: follow the vision stack; when it has
nothing, switch to the edge line, and stay on it until the two agree for a
few frames (or the edge line is gone for a while). On a straight the edge
line may lead into a side road, so it never overrides an agreeing stack; and
while on the edge line, a guess that starts away from the last one (another
line, say at a junction) is not taken (checking it against the stack's last
centre too would trust the stack's wrong pairs). In a tight corner the edge
line leads even over the stack: only it stays in view, and the width is fixed.
Units: metres and seconds; points in odom.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

from amode_drive.geometry import Point, Polyline


@dataclass(slots=True)
class LaneChoice:
    age_s: float = 0.4  # Older sightings are not used.
    apart_m: float = 0.05  # Centres closer than this agree.
    agree_frames: int = 3  # Back to the vision stack after this many agreements.
    edge_gone_s: float = 1.0  # Edge line unseen this long: back to the stack.
    jump_m: float = 0.05  # A guess starting further off the last path is another line.
    memory_s: float = 1.5  # How long the last edge guess counts.
    on_edge: bool = False
    agree: int = 0
    edge_seen: float = -math.inf
    last: list[Point] | None = None
    last_t: float = -math.inf

    def reset(self) -> None:
        self.on_edge, self.agree, self.edge_seen = False, 0, -math.inf
        self.last, self.last_t = None, -math.inf

    def pick(
        self, t, lane, lane_t, edge, edge_t, corner: bool = False
    ) -> tuple[list[Point] | None, float, str]:
        """(centre, its time, source) to follow now; source vision, edge or none.
        In a tight corner the edge line leads whenever it is seen."""
        if (
            edge is not None
            and len(edge) >= 3
            and self.on_edge
            and self.last
            and t - self.last_t <= self.memory_s
        ):
            if abs(Polyline(self.last).project(edge[0])[1]) > self.jump_m:
                edge = None  # Starts off the path just followed: another line.
        fresh = edge is not None and len(edge) >= 3 and t - edge_t <= self.age_s
        if corner and fresh:
            self.on_edge, self.agree, self.edge_seen = True, 0, t
            got = (edge, edge_t, 'edge')
        else:
            got = self._pick(t, lane, lane_t, edge, edge_t)
        if got[2] == 'edge':
            self.last, self.last_t = got[0], t
        return got

    def _pick(
        self,
        t: float,
        lane: list[Point] | None,
        lane_t: float,
        edge: list[Point] | None,
        edge_t: float,
    ) -> tuple[list[Point] | None, float, str]:
        lane_ok = lane is not None and len(lane) >= 3 and t - lane_t <= self.age_s
        edge_ok = edge is not None and len(edge) >= 3 and t - edge_t <= self.age_s
        if not edge_ok:
            if t - self.edge_seen > self.edge_gone_s:
                self.on_edge, self.agree = False, 0
            if self.on_edge or not lane_ok:
                return None, -math.inf, 'none'
            return lane, lane_t, 'vision'
        self.edge_seen = t
        if not lane_ok:
            self.on_edge, self.agree = True, 0
            return edge, edge_t, 'edge'
        if apart(lane, edge) <= self.apart_m:
            self.agree += 1
            if self.agree >= self.agree_frames:
                self.on_edge = False
        else:
            self.agree = 0
        if self.on_edge:
            return edge, edge_t, 'edge'
        return lane, lane_t, 'vision'


def apart(a: list[Point], b: list[Point]) -> float:
    """Sideways gap between two centre lines, at the middle of b."""
    return abs(Polyline(a).project(b[len(b) // 2])[1])
