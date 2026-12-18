"""G-3 roads off the loop and the signalised T-junction they meet at.

Three two-lane roads (west, north, east) meet in a 390 x 390 mm junction. The
junction has no south arm, so the movements are: west straight or left, north
left or right, east straight or right. Each approach ends where its movements branch.
Left and straight movements branch at the stop line. On the north and east
approaches the right turn's arc begins 20 mm before the stop line, so those
approaches branch there and the stop line crosses the start of both
movements (see f17_features.STOP_LINES). The west and east approaches are
315 mm straight, the north approach 402.5 mm.
"""

from __future__ import annotations

from amode_map.lanes import Registry
from amode_map.shapes import arc, chain, line

BX0, EX, NY, SY = 1025.0, 1415.0, 1112.5, 1502.5  # junction box edges
EB_Y, WB_Y = 1405.0, 1210.0  # eastbound / westbound lane centres
SB_X, NB_X = 1122.5, 1317.5  # southbound / northbound lane centres
STOP_W = 895.0  # west stop line
BRANCH_N, BRANCH_E = (
    962.5,
    1565.0,
)  # right-turn tangent points, 20 mm before the stop lines
LEFT_R, RIGHT_R = 292.5, 247.5  # lane-centre turn radii
INN, RINN = 332.5, 2107.5  # loop inner lane centres (left, right side)
TOP_INN = 332.5


def add_roads(reg: Registry) -> None:
    _loop_links(reg)
    _approaches(reg)
    _junction(reg)


def _loop_links(reg: Registry) -> None:
    r = RIGHT_R
    # Loop -> road (right turns off the inner lane).
    reg.add(
        'turn_left_to_w',
        'link',
        arc((580.0, SY + 150.0), r, 180, 270),
        ('w_eb',),
        'right',
    )
    reg.add(
        'turn_top_to_n',
        'link',
        arc((BX0 - 150.0, 580.0), r, 270, 360),
        ('n_sb',),
        'right',
    )
    reg.add(
        'turn_right_to_e',
        'link',
        arc((1860.0, NY - 150.0), r, 0, 90),
        ('e_wb',),
        'right',
    )
    # Road -> loop (right turns onto the inner lane, merging).
    reg.add(
        'turn_w_to_left',
        'link',
        arc((580.0, NY - 150.0), r, 90, 180),
        ('left_in_d',),
        'right',
    )
    reg.add(
        'turn_n_to_top',
        'link',
        arc((EX + 150.0, 580.0), r, 180, 270),
        ('top_in_c',),
        'right',
    )
    reg.add(
        'turn_e_to_right',
        'link',
        arc((1860.0, SY + 150.0), r, 270, 360),
        ('right_in_d',),
        'right',
    )


def _approaches(reg: Registry) -> None:
    # Approaches end where the junction movements branch.
    reg.add('w_eb', 'road_w', line((580.0, EB_Y), (STOP_W, EB_Y)), ('x_w_e', 'x_w_n'))
    reg.add('n_sb', 'road_n', line((SB_X, 580.0), (SB_X, BRANCH_N)), ('x_n_w', 'x_n_e'))
    reg.add(
        'e_wb', 'road_e', line((1860.0, WB_Y), (BRANCH_E, WB_Y)), ('x_e_w', 'x_e_n')
    )
    # Exits towards the loop.
    reg.add('w_wb_a', 'road_w', line((BX0, WB_Y), (BX0 - 150.0, WB_Y)), ('w_wb_b',))
    reg.add(
        'w_wb_b',
        'road_w',
        line((BX0 - 150.0, WB_Y), (580.0, WB_Y)),
        ('turn_w_to_left',),
    )
    reg.add('n_nb_a', 'road_n', line((NB_X, NY), (NB_X, BRANCH_N)), ('n_nb_b',))
    reg.add(
        'n_nb_b', 'road_n', line((NB_X, BRANCH_N), (NB_X, 580.0)), ('turn_n_to_top',)
    )
    reg.add('e_eb', 'road_e', line((EX, EB_Y), (1860.0, EB_Y)), ('turn_e_to_right',))


def _junction(reg: Registry) -> None:
    # West approach: straight through, or left towards the north road.
    reg.add(
        'x_w_e', 'junction', line((STOP_W, EB_Y), (EX, EB_Y)), ('e_eb',), 'straight'
    )
    w_left = chain(line((STOP_W, EB_Y), (BX0, EB_Y)), arc((BX0, NY), LEFT_R, 90, 0))
    reg.add('x_w_n', 'junction', w_left, ('n_nb_a',), 'left')
    # North approach: right towards the west road, or left towards the east road.
    n_right = arc((BX0 - 150.0, BRANCH_N), RIGHT_R, 0, 90)
    reg.add('x_n_w', 'junction', n_right, ('w_wb_b',), 'right')
    n_left = chain(line((SB_X, BRANCH_N), (SB_X, NY)), arc((EX, NY), LEFT_R, 180, 90))
    reg.add('x_n_e', 'junction', n_left, ('e_eb',), 'left')
    # East approach: straight through, or right towards the north road.
    reg.add(
        'x_e_w',
        'junction',
        line((BRANCH_E, WB_Y), (BX0, WB_Y)),
        ('w_wb_a',),
        'straight',
    )
    e_right = arc((BRANCH_E, NY - 150.0), RIGHT_R, 90, 180)
    reg.add('x_e_n', 'junction', e_right, ('n_nb_b',), 'right')
