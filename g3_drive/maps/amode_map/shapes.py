"""Geometry in the F-17 drawing frame: millimetres, x right, y down.

The floor print and this map come from the same numbers, so a point here is
the same point on the printed board. `export` converts to the map frame
(metres, x east, y north) only at the end.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

Point = tuple[float, float]

W, H = 2440.0, 2225.0  # board size
L, R = 195.0, 150.0  # lane width, inner edge radius of every rounded corner
STEP = 20.0  # spacing of sampled centreline points


@dataclass(frozen=True, slots=True)
class Piece:
    """A sampled centreline piece and its smallest bend radius (None: straight)."""

    points: tuple[Point, ...]
    radius: float | None


def line(a: Point, b: Point) -> Piece:
    n = max(1, math.ceil(math.dist(a, b) / STEP))
    return Piece(
        tuple(
            (a[0] + (b[0] - a[0]) * i / n, a[1] + (b[1] - a[1]) * i / n)
            for i in range(n + 1)
        ),
        None,
    )


def arc(c: Point, r: float, a0: float, a1: float) -> Piece:
    """Arc around c from angle a0 to a1 in degrees (y down, so 90 points down)."""
    n = max(2, math.ceil(math.radians(abs(a1 - a0)) * r / STEP))
    angles = (math.radians(a0 + (a1 - a0) * i / n) for i in range(n + 1))
    return Piece(
        tuple((c[0] + r * math.cos(t), c[1] + r * math.sin(t)) for t in angles), r
    )


def taper(a: Point, b: Point) -> Piece:
    """Smoothstep sideways shift from a to b along x, as drawn for the cargo lane."""
    n = 24
    dx, dy = b[0] - a[0], b[1] - a[1]
    pts = tuple(
        (a[0] + dx * u, a[1] + dy * (3 * u * u - 2 * u**3))
        for u in (i / n for i in range(n + 1))
    )
    return Piece(pts, dx * dx / (6 * abs(dy)))  # radius at the sharpest bend


def chain(*pieces: Piece) -> Piece:
    """Join pieces end to start into one piece."""
    pts: list[Point] = []
    for p in pieces:
        pts.extend(p.points if not pts else p.points[1:])
    radii = [p.radius for p in pieces if p.radius is not None]
    return Piece(tuple(pts), min(radii) if radii else None)
