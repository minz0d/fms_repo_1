"""Which seen stop lines are real: they stay put on the floor while we move.

A painted line keeps its floor position (odom frame) frame after frame while
the robot drives towards it. A shine on the board from a ceiling light, or a
one-frame false find, does not: a reflection moves along with the camera. So
a line counts only after several sightings agree on one floor spot over some
robot travel, the spot moving less than half as far as the robot did; later
agreeing sightings refine it (the nearest is the most exact). Units: metres; points in odom.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

from amode_drive.geometry import Point


@dataclass(slots=True)
class LineMemory:
    agree_m: float = 0.04  # Sightings this close are the same floor spot.
    sightings: int = 3  # Needed before a line counts ...
    travel_m: float = 0.04  # ... spread over at least this much robot travel.
    line: Point | None = None  # The confirmed line, odom.
    seen: list[tuple[Point, Point]] = field(default_factory=list)  # (line, robot)

    def clear(self) -> None:
        self.line, self.seen = None, []

    def add(self, spot: Point, robot: Point) -> None:
        """One sighting of a stop line at spot while the robot was at robot."""
        if self.line is not None:
            if math.dist(spot, self.line) <= self.agree_m:
                self.line = spot  # Newest is nearest, so most exact.
            return
        self.seen = [s for s in self.seen if math.dist(s[0], spot) <= self.agree_m]
        self.seen.append((spot, robot))
        moved = math.dist(self.seen[0][1], robot)
        drift = math.dist(self.seen[0][0], spot)
        if len(self.seen) >= self.sightings and moved >= self.travel_m:
            if drift <= 0.5 * moved:  # Moving along with us: a reflection.
                self.line = spot
