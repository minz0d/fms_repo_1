"""G-3 map features other than lanes, in the drawing frame (mm, y down).

No depot building, parking bays or cargo areas: parking and cargo are shown on
their own boards. Twelve kerbside stops S1-S12, each at the right kerb in
front of a named building, give dispatch and route planning real choices.
Idle vehicles wait and charge in the depot bays D1-D4 in the lower island.
Signal heads stand on the far right of each approach, where the camera sees
them 55-80 cm ahead of the stop line; three yield lines without a signal
mark where the roads join the loop.
"""

from __future__ import annotations

from amode_map.shapes import H, W


def rect(x0: float, y0: float, x1: float, y1: float) -> list[tuple[float, float]]:
    return [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]


STOP_LINES = (
    # id, line end points, where the lane centre crosses it, travel direction,
    # lanelets the line crosses, signal (None: a yield line)
    (
        'SL-W',
        ((895.0, 1307.5), (895.0, 1502.5)),
        (895.0, 1405.0),
        (1, 0),
        ('x_w_e', 'x_w_n'),
        'TL-W',
    ),
    (
        'SL-N',
        ((1025.0, 982.5), (1220.0, 982.5)),
        (1122.5, 982.5),
        (0, 1),
        ('x_n_w', 'x_n_e'),
        'TL-N',
    ),
    (
        'SL-E',
        ((1545.0, 1112.5), (1545.0, 1307.5)),
        (1545.0, 1210.0),
        (-1, 0),
        ('x_e_w', 'x_e_n'),
        'TL-E',
    ),
    # Yield lines where each road's right turn onto the loop begins.
    (
        'YL-W',
        ((580.0, 1112.5), (580.0, 1307.5)),
        (580.0, 1210.0),
        (-1, 0),
        ('turn_w_to_left',),
        None,
    ),
    (
        'YL-N',
        ((1220.0, 580.0), (1415.0, 580.0)),
        (1317.5, 580.0),
        (0, -1),
        ('turn_n_to_top',),
        None,
    ),
    (
        'YL-E',
        ((1860.0, 1307.5), (1860.0, 1502.5)),
        (1860.0, 1405.0),
        (1, 0),
        ('turn_e_to_right',),
        None,
    ),
)

SIGNALS = (
    # id, approach, stop line, head, pole (None: pole under the head)
    ('TL-W', 'west', 'SL-W', (1442.5, 1555.0), None),
    ('TL-N', 'north', 'SL-N', (1105.0, 1555.0), None),
    ('TL-E', 'east', 'SL-E', (997.5, 1060.0), (940.0, 1030.0)),
)

# The two-phase signal controller (signal_latest phases) drives the heads:
# the north road on its NORTH phases, the west-east road on its EAST phases.
# The west approach's left turn is permissive: it yields to eastern traffic.
HEAD_PHASES = {
    'TL-N': ('NORTH_GREEN', 'NORTH_YELLOW'),
    'TL-W': ('EAST_GREEN', 'EAST_YELLOW'),
    'TL-E': ('EAST_GREEN', 'EAST_YELLOW'),
}

CROSSWALKS = (
    ('CW-W', rect(925, 1112.5, 1015, 1502.5)),
    ('CW-E', rect(1425, 1112.5, 1515, 1502.5)),
    ('CW-N', rect(1025, 1012.5, 1415, 1102.5)),
    ('CW-SCHOOL', rect(1540, 1990, 1620, 2185)),  # No signal, no stop line.
)

ZONES = (
    # id, kind, outline
    ('ZONE-SCHOOL', 'school_30', rect(1000, 2000, 1860, 2175)),
)

PLACES = (
    # id, kind, point, lanelet the vehicle stops on (None: off the lane graph).
    # Every stop is at the right kerb of its lane, in front of its building.
    ('S1', 'stop', (760.0, 1210.0), 'w_wb_b'),
    ('S2', 'stop', (332.5, 770.0), 'left_in_d'),
    ('S3', 'stop', (1317.5, 700.0), 'n_nb_b'),
    ('S4', 'stop', (1620.0, 1405.0), 'e_eb'),
    ('S5', 'stop', (730.0, 332.5), 'top_in_a'),
    ('S6', 'stop', (1122.5, 700.0), 'n_sb'),
    ('S7', 'stop', (2107.5, 770.0), 'right_in_a'),
    ('S8', 'stop', (1300.0, 2087.5), 'bottom_b'),
    ('S9', 'stop', (1820.0, 2087.5), 'bottom_b'),
    ('S10', 'stop', (1790.0, 1210.0), 'e_wb'),
    ('S11', 'stop', (1710.0, 332.5), 'top_in_c'),
    ('S12', 'stop', (2107.5, 1750.0), 'right_in_d'),
    # Depot: the aisle end is where a vehicle turns on the spot into its bay.
    ('DEPOT', 'depot', (780.0, 1747.5), 'depot_aisle'),
    ('D1', 'depot_bay', (582.5, 1652.5), None),
    ('D2', 'depot_bay', (977.5, 1652.5), None),
    ('D3', 'depot_bay', (582.5, 1842.5), None),
    ('D4', 'depot_bay', (977.5, 1842.5), None),
    # Waiting stands: where an idle vehicle parks instead of the depot. Each is
    # on the outer lane of a two-lane side, away from kerb stops and merges, so
    # traffic passes on the inner lane. Not marked on the board, not a ride stop.
    ('W1', 'stand', (137.5, 1480.0), 'left_out_b'),
    ('W2', 'stand', (137.5, 1135.0), 'left_out_c'),
    ('W3', 'stand', (1082.0, 137.5), 'top_out_b'),
    ('W4', 'stand', (2302.5, 1135.0), 'right_out_b'),
)

NAMES = {
    # Display names (Korean, as on the board).
    'S1': '주민센터',
    'S2': '병원',
    'S3': '지하철역',
    'S4': '마트',
    'S5': '시청',
    'S6': '도서관',
    'S7': '경찰서',
    'S8': '학교',
    'S9': '아파트',
    'S10': '공원',
    'S11': '우체국',
    'S12': '소방서',
    'DEPOT': '차량 대기소',
    # Waiting stands (not on the board).
    'W1': '대기 자리 1',
    'W2': '대기 자리 2',
    'W3': '대기 자리 3',
    'W4': '대기 자리 4',
}

AREAS = {
    # Outlines for places that are areas rather than points.
    'DEPOT': rect(482.5, 1557.5, 1077.5, 1937.5),
    'D1': rect(482.5, 1557.5, 682.5, 1747.5),
    'D2': rect(877.5, 1557.5, 1077.5, 1747.5),
    'D3': rect(482.5, 1747.5, 682.5, 1937.5),
    'D4': rect(877.5, 1747.5, 1077.5, 1937.5),
}

BUILDINGS = (
    ('B-NW', 'building', rect(10, 10, 160, 160)),
    ('B-NE', 'building', rect(W - 160, 10, W - 10, 160)),
    ('B-SW', 'building', rect(10, H - 100, 100, H - 10)),
    ('B-SE', 'building', rect(W - 100, H - 100, W - 10, H - 10)),
    # One building per stop (the park has trees), 150 mm or more from every lane.
    ('B-S1', 'community_center', rect(650, 985, 870, 1060)),
    ('B-S2', 'hospital', rect(485, 685, 635, 855)),
    ('B-S3', 'subway_station', rect(1470, 620, 1620, 780)),
    ('B-S4', 'mart', rect(1510, 1555, 1730, 1630)),
    ('B-S5', 'city_hall', rect(625, 485, 835, 590)),
    ('B-S6', 'library', rect(820, 620, 970, 780)),
    ('B-S7', 'police_station', rect(1805, 685, 1955, 855)),
    ('B-S8', 'school', rect(1190, 1830, 1410, 1935)),
    ('B-S9', 'apartment', rect(1670, 1830, 1860, 1935)),
    ('B-S11', 'post_office', rect(1605, 485, 1815, 590)),
    ('B-S12', 'fire_station', rect(1805, 1670, 1955, 1810)),
)

TREES = ((1710.0, 1005.0), (1790.0, 1025.0), (1870.0, 1005.0))  # The park (S10).
TREE_RADIUS = 32.0

SIGNS = (
    ('SIGN-30', 'speed_30', (1895.0, 1900.0)),
    ('SIGN-50', 'speed_50', (1115.0, 1935.0)),
)

# U-shaped wall along the board's left, top and right edges (bottom open).
WALL = ((0.0, H), (0.0, 0.0), (W, 0.0), (W, H))
