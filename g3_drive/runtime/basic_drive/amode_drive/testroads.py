"""Simple tape roads to test each basic driving skill on a real Pinky.

Each road is a few metres of tape with its own small map. Metres, origin at
the lower-left of the tape area, y up. Lane width 0.195, edges are solid
lines, the lane divider dashed, turn guides dotted. `tape(key)` lists the
lines to lay; the map has the lane centres between them.

    T1 lane keeping: straight, 90 degree right bend, straight
    T2 stop line, then a right or a left turn
    T3 speed signs (30 zone) and a signal stop line on one 1.2 m straight
    T4 two lanes: lane change (skill 4), with boxes as cars (skill 5)
    X  the board's crossing from the west: stop line, the measured right and
       left turns (amode_drive.junction.TURNS), signal TL-W
"""

from __future__ import annotations

import math

from amode_drive.geometry import Point, offset
from amode_drive.junction import TURNS
from amode_drive.plan import DriveMap

HALF = 0.0975  # Half lane width.


def _line(a: Point, b: Point, step: float = 0.02) -> list[Point]:
    n = max(1, math.ceil(math.dist(a, b) / step))
    return [
        (a[0] + (b[0] - a[0]) * i / n, a[1] + (b[1] - a[1]) * i / n)
        for i in range(n + 1)
    ]


def _arc(c: Point, r: float, a0: float, a1: float) -> list[Point]:
    n = max(2, math.ceil(abs(math.radians(a1 - a0)) * r / 0.02))
    angles = [math.radians(a0 + (a1 - a0) * i / n) for i in range(n + 1)]
    return [(c[0] + r * math.cos(t), c[1] + r * math.sin(t)) for t in angles]


def _lane(lane_id, pts, nxt=(), road='test', move='lane', zone='city_50', **change):
    return {'id': lane_id, 'road': road, 'maneuver': move, 'speed_zone': zone,
            'access': 'all', 'successors': list(nxt),
            'change_left': change.get('left'), 'change_right': change.get('right'),
            'points': [list(p) for p in pts]}  # fmt: skip


def _doc(key, lanes, lines=(), signals=(), signs=()):
    return {'map_id': f'amode-test-{key}', 'version': '1', 'frame': 'tape area',
            'speed_limits_mps': {'city_50': 0.10, 'school_30': 0.06},
            'lanelets': lanes, 'stop_lines': list(lines), 'signals': list(signals),
            'places': [], 'props': list(signs)}  # fmt: skip


def _edges(pts):
    return [('solid', offset(pts, HALF)), ('solid', offset(pts, -HALF))]


def _stop(x, y, lanes):
    return {'id': 'SL', 'points': [[x - HALF, y], [x + HALF, y]],
            'lanelets': lanes, 'signal': 'TL'}  # fmt: skip


def t1():
    a = _line((0.2, 0.0), (0.2, 0.8))
    b = _arc((0.6, 0.8), 0.4, 180, 90)  # Right bend, centre radius 0.40 m.
    c = _line((0.6, 1.2), (1.3, 1.2))
    lanes = [_lane('a', a, 'b'), _lane('b', b, 'c'), _lane('c', c)]
    return _doc('T1', lanes), _edges(a + b[1:] + c[1:])


def t2():
    app = _line((0.8, 0.0), (0.8, 0.6))
    right = _arc((1.05, 0.6), 0.25, 180, 90)  # Right turn, radius 0.25 m.
    left = _arc((0.35, 0.6), 0.45, 0, 90)  # Left turn, radius 0.45 m.
    r_out, l_out = _line((1.05, 0.85), (1.4, 0.85)), _line((0.35, 1.05), (0.0, 1.05))
    lanes = [
        _lane('in', app, ('right', 'left')),
        _lane('right', right, ('r_out',), 'junction', 'right'),
        _lane('left', left, ('l_out',), 'junction', 'left'),
        _lane('r_out', r_out),
        _lane('l_out', l_out),
    ]
    stop = _stop(0.8, 0.6, ['right', 'left'])
    sig = {'id': 'TL', 'stop_line': 'SL', 'head': [1.05, 1.1],
           'green_phase': 'NORTH_GREEN', 'yellow_phase': 'NORTH_YELLOW'}  # fmt: skip
    tape = [*_edges(app), ('stop', stop['points']), *_edges(r_out), *_edges(l_out)]
    tape += [('dotted', offset(p, s)) for p in (right, left) for s in (HALF, -HALF)]
    return _doc('T2', lanes, [stop], [sig]), tape


def t3():
    ys = (0.0, 0.3, 0.9, 1.2, 1.5)
    pts = [_line((0.2, y0), (0.2, y1)) for y0, y1 in zip(ys, ys[1:], strict=False)]
    lanes = [
        _lane('a', pts[0], ('zone',)),
        _lane('zone', pts[1], ('b',), zone='school_30'),
        _lane('b', pts[2], ('x',)),
        _lane('x', pts[3], road='junction'),
    ]
    stop = _stop(0.2, 1.2, ['x'])
    sig = {'id': 'TL', 'stop_line': 'SL', 'head': [0.4, 1.5],
           'green_phase': 'EAST_GREEN', 'yellow_phase': 'EAST_YELLOW'}  # fmt: skip
    signs = [{'id': 'SIGN-30', 'kind': 'speed_30', 'point': [0.4, 0.3]},
             {'id': 'SIGN-50', 'kind': 'speed_50', 'point': [0.4, 0.9]}]  # fmt: skip
    tape = [*_edges(_line((0.2, 0.0), (0.2, 1.2))), ('stop', stop['points'])]
    return _doc('T3', lanes, [stop], [sig], signs), tape


def t4():
    lanes = []
    for side, y, other in (('l', 0.3925, 'r'), ('r', 0.1975, 'l')):
        for part, x0, x1 in (('1', 0.0, 0.6), ('2', 0.6, 1.6)):
            nxt = (f'{side}2',) if part == '1' else ()
            key = 'right' if side == 'l' else 'left'
            pts = _line((x0, y), (x1, y))
            lanes.append(_lane(f'{side}{part}', pts, nxt, **{key: f'{other}{part}'}))
    tape = [('solid', [(0.0, 0.1), (1.6, 0.1)]),
            ('dashed', [(0.0, 0.295), (1.6, 0.295)]),
            ('solid', [(0.0, 0.49), (1.6, 0.49)])]  # fmt: skip
    return _doc('T4', lanes), tape


def x():
    app = _line((0.8, 0.0), (0.8, 0.7))
    lanes, tape = [_lane('in', app, ('right', 'left'))], [*_edges(app)]
    for turn, side in (('right', 1.0), ('left', -1.0)):
        r, lead = TURNS[turn].radius, TURNS[turn].lead_m
        c = (0.8 + side * r, 0.7 + lead)
        arc = _arc(c, r, 90 + side * 90, 90)
        out = _line((c[0], c[1] + r), (c[0] + side * 0.45, c[1] + r))
        pts = [*_line((0.8, 0.7), (0.8, 0.7 + lead)), *arc[1:]]
        lanes += [_lane(turn, pts, (f'{turn}_out',), 'junction', turn),
                  _lane(f'{turn}_out', out)]  # fmt: skip
        tape += _edges(out)
    stop = {**_stop(0.8, 0.7, ['right', 'left']), 'signal': 'TL-W'}
    sig = {'id': 'TL-W', 'stop_line': 'SL', 'head': [1.1, 1.1],
           'green_phase': 'EAST_GREEN', 'yellow_phase': 'EAST_YELLOW'}  # fmt: skip
    return _doc('X', lanes, [stop], [sig]), [*tape, ('stop', stop['points'])]


BUILD = {'T1': t1, 'T2': t2, 'T3': t3, 'T4': t4, 'X': x}
TITLES = {
    'T1': 'Lane keeping: 0.8 m straight, right bend (radius 0.4 m), 0.7 m straight',
    'T2': 'Stop line, then right turn (radius 0.25 m) or left turn (0.45 m)',
    'T3': 'Speed signs: 30 zone from 0.3 to 0.9 m, signal stop line at 1.2 m',
    'T4': 'Two lanes, 1.6 m: lane change; boxes as cars for skill 5',
    'X': "The board's crossing: stop line, measured right and left turns",
}


def road_map(key: str) -> DriveMap:
    return DriveMap(BUILD[key]()[0])


def tape(key: str) -> list[tuple[str, list[Point]]]:
    return BUILD[key]()[1]


def prepare(scenario, doc: dict | None = None):
    """(map, ego stops, actor stops) for a scenario, on its test road if any."""
    road = scenario.road.removeprefix('vision').lstrip(':')  # LK: road to place.
    if road:
        dmap = road_map(road)
    else:
        if doc is None:
            from amode_map.export import to_dict

            doc = to_dict()
        dmap = DriveMap(doc)
    return dmap, list(scenario.stops), [list(a.stops) for a in scenario.actors]
