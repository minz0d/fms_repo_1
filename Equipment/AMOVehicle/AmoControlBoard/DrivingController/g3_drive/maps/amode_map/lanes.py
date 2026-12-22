"""Lanelet record and the registry that the F-17 builders fill."""

from __future__ import annotations

from dataclasses import dataclass, field

from amode_map.shapes import Piece

CITY_50, SCHOOL_30 = 'city_50', 'school_30'
ALL, CARGO = 'all', 'cargo'  # who may drive a lanelet


@dataclass(slots=True)
class Lanelet:
    """One directed lane piece: its centreline runs in the direction of travel.

    `left` / `right` name the parallel lanelet a vehicle may change into
    (dashed divider). `maneuver` says what the piece does at a junction.
    """

    id: str
    road: str
    maneuver: str
    piece: Piece
    successors: list[str] = field(default_factory=list)
    left: str | None = None
    right: str | None = None
    zone: str = CITY_50
    access: str = ALL


class Registry:
    def __init__(self) -> None:
        self.lanelets: dict[str, Lanelet] = {}

    def add(
        self,
        lane_id: str,
        road: str,
        piece: Piece,
        successors: tuple[str, ...] = (),
        maneuver: str = 'lane',
        zone: str = CITY_50,
        access: str = ALL,
    ) -> None:
        if lane_id in self.lanelets:
            raise ValueError(f'duplicate lanelet {lane_id}')
        self.lanelets[lane_id] = Lanelet(
            lane_id, road, maneuver, piece, list(successors), zone=zone, access=access
        )

    def pair(self, left_id: str, right_id: str) -> None:
        """Mark two parallel lanelets as a dashed-divider pair (left lane, right lane)."""
        self.lanelets[left_id].right = right_id
        self.lanelets[right_id].left = left_id
