"""The shared road map, as typed records the map view can draw.

The document follows maps/README.md: metres, origin at the board's lower-left
corner, x right and y up. Without a file the map comes from the installed
amode-map package, so the admin and the map code never drift apart.
"""

from __future__ import annotations

import json
from dataclasses import dataclass, field
from pathlib import Path

Point = tuple[float, float]


@dataclass(frozen=True, slots=True)
class Lane:
    id: str
    road: str
    maneuver: str
    zone: str
    points: tuple[Point, ...]
    successors: tuple[str, ...]
    change_left: str | None
    change_right: str | None


@dataclass(frozen=True, slots=True)
class Feature:
    """A named map item: a point, a polyline or polygon, or both."""

    id: str
    kind: str
    point: Point | None = None
    shape: tuple[Point, ...] = ()
    radius_m: float | None = None
    ref: str | None = None  # Stop line for a signal, lanelet for a place.
    phases: tuple[str, ...] = ()  # Signal: controller phases for green, yellow.
    name: str = ''  # Display name of a place (e.g. the building at a stop).


@dataclass(frozen=True, slots=True)
class RoadMap:
    map_id: str
    version: str
    board: Point
    speed_limits: dict[str, float]
    lanes: tuple[Lane, ...]
    stop_lines: tuple[Feature, ...]
    signals: tuple[Feature, ...]
    crosswalks: tuple[Feature, ...]
    zones: tuple[Feature, ...]
    places: tuple[Feature, ...]
    props: tuple[Feature, ...]
    walls: tuple[tuple[Point, ...], ...]
    known_issues: tuple[str, ...] = field(default=())

    def head_phases(self) -> dict[str, tuple[str, ...]]:
        return {s.id: s.phases for s in self.signals}

    def place_points(self) -> dict[str, Point]:
        return {p.id: p.point for p in self.places if p.point is not None}


def _pt(value) -> Point:
    return (float(value[0]), float(value[1]))


def _pts(values) -> tuple[Point, ...]:
    return tuple(_pt(v) for v in values or ())


def parse(doc: dict) -> RoadMap:
    """Turn a map document into records; a missing required key raises KeyError."""
    lanes = tuple(
        Lane(
            lane['id'],
            lane['road'],
            lane['maneuver'],
            lane['speed_zone'],
            _pts(lane['points']),
            tuple(lane['successors']),
            lane.get('change_left'),
            lane.get('change_right'),
        )
        for lane in doc['lanelets']
    )

    def feats(key: str, kind: str = '') -> tuple[Feature, ...]:
        return tuple(
            Feature(
                f['id'],
                f.get('kind', kind),
                _pt(f['point']) if f.get('point') else None,
                _pts(f.get('polygon') or f.get('points')),
                f.get('radius_m'),
                f.get('stop_line') or f.get('lanelet'),
                name=f.get('name') or '',
            )
            for f in doc.get(key, ())
        )

    signals = tuple(
        Feature(
            s['id'],
            s['approach'],
            _pt(s['head']),
            (_pt(s['pole']),),
            ref=s['stop_line'],
            phases=(s.get('green_phase', ''), s.get('yellow_phase', '')),
        )
        for s in doc.get('signals', ())
    )
    return RoadMap(
        doc['map_id'],
        doc['version'],
        _pt(doc['frame']['board_m']),
        dict(doc.get('speed_limits_mps', {})),
        lanes,
        feats('stop_lines', 'stop_line'),
        signals,
        feats('crosswalks', 'crosswalk'),
        feats('zones'),
        feats('places'),
        feats('props'),
        tuple(_pts(w) for w in doc.get('walls', ())),
        tuple(doc.get('known_issues', ())),
    )


def load(path: str | Path | None = None) -> RoadMap:
    """Read a map file, or build the current map from the amode-map package."""
    if path:
        return parse(json.loads(Path(path).read_text(encoding='utf-8')))
    from amode_map.export import to_dict

    return parse(to_dict())
