"""G-3 outer loop: one-way clockwise, two lanes on the left, top and right
sides and one lane along the bottom, and the vehicle depot in the lower island.

The outer lane is the left lane (1st lane) and the inner lane the right lane
(2nd lane). Straight sides are split where a road joins, so lane-change pairs
line up one to one. The depot is a dead-end aisle off the bottom lane: in by a
right turn, a turn on the spot at the bays, out by a right turn onto the same
lane. Its two turns are tighter than the vision limit and are driven slowly on
a laid path (validate.KNOWN_TIGHT).
"""

from __future__ import annotations

from itertools import pairwise

from amode_map.lanes import CITY_50, SCHOOL_30, Registry
from amode_map.shapes import arc, line

OUT, INN = 137.5, 332.5  # top / left lane centres from the board edge
ROUT, RINN = 2302.5, 2107.5  # right side lane centres
BOT = 2087.5  # bottom lane centre
TOP_X = (580.0, 875.0, 1565.0, 1860.0)  # top side split points (west to east)
SIDE_Y = (580.0, 962.5, 1307.5, 1652.5, 1840.0)  # left / right side split points
HA, HD = 1000.0, 580.0  # school zone ends at HA; the bottom lane forks at HD
DEPOT_X, DEPOT_R = 780.0, 150.0  # depot aisle centre, lane-centre turn radius
DEPOT_Y = (1937.5, 1747.5)  # aisle: from the gate turns up to the bays' middle


def add_loop(reg: Registry) -> None:
    _sides(reg)
    _corners(reg)
    _bottom(reg)
    _depot(reg)


def _sides(reg: Registry) -> None:
    _side(reg, 'top', 'loop_top', TOP_X, lambda v, c: ((v, c), 'tr'))  # a, b, c
    _side(reg, 'right', 'loop_right', SIDE_Y, lambda v, c: ((c, v), 'br'))
    _side(reg, 'left', 'loop_left', SIDE_Y[::-1], lambda v, c: ((c, v), 'tl'))
    # Branches off the inner lanes into the roads (added in f17_roads).
    reg.lanelets['top_in_a'].successors.append('turn_top_to_n')
    reg.lanelets['right_in_a'].successors.append('turn_right_to_e')
    reg.lanelets['left_in_a'].successors.append('turn_left_to_w')


def _side(reg: Registry, side: str, road: str, splits, at) -> None:
    """Two parallel lanes split into parts a, b, c, ... at the given positions."""
    centres = {'top': (OUT, INN), 'right': (ROUT, RINN), 'left': (OUT, INN)}[side]
    parts = 'abcd'[: len(splits) - 1]
    for i, (v0, v1) in enumerate(pairwise(splits)):
        part = parts[i]
        for lane, c in zip(('out', 'in'), centres, strict=True):
            (p0, corner), (p1, _) = at(v0, c), at(v1, c)
            last = i == len(parts) - 1
            nxt = f'{corner}_{lane}' if last else f'{side}_{lane}_{parts[i + 1]}'
            reg.add(f'{side}_{lane}_{part}', road, line(p0, p1), (nxt,))
        reg.pair(f'{side}_out_{part}', f'{side}_in_{part}')


def _corners(reg: Registry) -> None:
    tl, tr = (580.0, 580.0), (1860.0, 580.0)
    reg.add('tl_out', 'loop_corner', arc(tl, 442.5, 180, 270), ('top_out_a',))
    reg.add('tl_in', 'loop_corner', arc(tl, 247.5, 180, 270), ('top_in_a',))
    reg.add('tr_out', 'loop_corner', arc(tr, 442.5, 270, 360), ('right_out_a',))
    reg.add('tr_in', 'loop_corner', arc(tr, 247.5, 270, 360), ('right_in_a',))
    # Bottom-right: two lanes merge into one; bottom-left: one splits into two.
    reg.add(
        'br_out',
        'loop_corner',
        arc((2055.0, 1840.0), 247.5, 0, 90),
        ('bottom_a',),
        'merge',
    )
    reg.add(
        'br_in',
        'loop_corner',
        arc((1860.0, 1840.0), 247.5, 0, 90),
        ('bottom_b',),
        'merge',
    )
    reg.add(
        'bl_out',
        'loop_corner',
        arc((385.0, 1840.0), 247.5, 90, 180),
        ('left_out_a',),
        'split',
    )
    reg.add(
        'bl_in',
        'loop_corner',
        arc((580.0, 1840.0), 247.5, 90, 180),
        ('left_in_a',),
        'split',
    )


def _bottom(reg: Registry) -> None:
    gate_in, gate_out = DEPOT_X + DEPOT_R, DEPOT_X - DEPOT_R  # 930, 630
    parts = (
        # id, from x, to x, successors, zone
        ('bottom_a', 2055.0, 1860.0, ('bottom_b',), CITY_50),
        ('bottom_b', 1860.0, HA, ('bottom_c',), SCHOOL_30),
        ('bottom_c', HA, gate_in, ('bottom_e', 'depot_in'), CITY_50),
        ('bottom_e', gate_in, gate_out, ('bottom_f',), CITY_50),
        ('bottom_f', gate_out, HD, ('bottom_d', 'bl_in'), CITY_50),
        ('bottom_d', HD, 385.0, ('bl_out',), CITY_50),
    )
    for lane_id, x0, x1, nxt, zone in parts:
        reg.add(lane_id, 'loop_bottom', line((x0, BOT), (x1, BOT)), nxt, zone=zone)


def _depot(reg: Registry) -> None:
    """Bottom lane -> aisle (north) -> turn on the spot -> aisle (south) -> lane."""
    x, r, (y0, y1) = DEPOT_X, DEPOT_R, DEPOT_Y
    reg.add('depot_in', 'depot', arc((x + r, y0), r, 90, 180), ('depot_aisle',))
    reg.add('depot_aisle', 'depot', line((x, y0), (x, y1)), ('depot_exit',))
    reg.add('depot_exit', 'depot', line((x, y1), (x, y0)), ('depot_out',))
    reg.add('depot_out', 'depot', arc((x - r, y0), r, 0, 90), ('bottom_f',))
