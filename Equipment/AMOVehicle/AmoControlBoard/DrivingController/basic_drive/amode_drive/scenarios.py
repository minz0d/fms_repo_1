"""The five basic driving functions as runnable scenarios on the F-17 map.

1 lane centre keeping, 2 stop line and right and left turns, 3 signals and
signs, 4 lane change, 5 lane change with vehicles ahead and behind. Stops are
(lane id, metres along the lane); the first stop is where the robot is placed.
The same definitions drive the simulator and the real robot.
"""

from __future__ import annotations

from dataclasses import dataclass, field

Stop = tuple[str, float]


@dataclass(frozen=True, slots=True)
class Actor:
    name: str
    stops: tuple[Stop, ...]
    speed: float  # 0 for a parked vehicle.


@dataclass(frozen=True, slots=True)
class Scenario:
    key: str
    function: int
    title: str
    stops: tuple[Stop, ...]
    actors: tuple[Actor, ...] = ()
    signals: str = 'sim'  # sim, topic (real controller) or none (stop and go)
    phase_offset: float = 0.0  # Seconds into the simulated signal cycle.
    seconds: float = 200.0
    expect: dict = field(default_factory=dict)
    road: str = ''  # Test road (amode_drive.testroads) instead of the full board.
    # road 'vision[:<test road>]': no map, follow the seen lane for `distance`
    # metres (any real track); the road only places the simulated robot.
    distance: float = 0.0
    stop_line: bool = False  # Lane keeping: stop at the first stop line seen.
    turn: str = ''  # Lane keeping: there the signal decides, then left or right.
    head: str = 'TL-W'  # Signal head of that stop line.
    changes: tuple[tuple[float, str], ...] = ()  # Lane keeping: (after m, side).
    room: tuple[int, int] = (0, 0)  # Lane keeping: lanes beside (left, right),
    # where it may overtake a slow or parked vehicle.


def _test(key, fn, title, road, stops, **kw) -> Scenario:
    return Scenario(key, fn, title, stops, road=road, seconds=90.0, **kw)


# Runs on the simple tape roads (amode_drive.testroads); stops on their lanes.
TEST_RUNS = (
    _test('LK', 1, 'Lane keeping by the seen lines only (no map), 1.5 m', 'vision:T1',
          (('a', 0.05), ('c', 0.55)), signals='none', distance=1.5),
    _test('LS', 2, 'Lane keeping to the first stop line seen (no map)', 'vision:T2',
          (('in', 0.05), ('r_out', 0.25)), signals='none', distance=2.0,
          stop_line=True),
    _test('V2R', 2, 'Board crossing, no map: signal at the line, right turn',
          'vision:X', (('in', 0.05), ('right_out', 0.4)), distance=3.0,
          stop_line=True, turn='right', expect={'turns': ('right',)}),
    _test('V2L', 2, 'Board crossing, no map: signal at the line, left turn',
          'vision:X', (('in', 0.05), ('left_out', 0.4)), distance=3.0,
          stop_line=True, turn='left', phase_offset=12.0,
          expect={'turns': ('left',)}),
    _test('V4R', 4, 'Two lanes, no map: change to the right lane after 0.3 m',
          'vision:T4', (('l1', 0.05), ('r2', 0.8)), signals='none', distance=1.3,
          changes=((0.3, 'right'),), expect={'changes': 1, 'end_lane': 'r'}),
    _test('V4L', 4, 'Two lanes, no map: change to the left lane after 0.3 m',
          'vision:T4', (('r1', 0.05), ('l2', 0.8)), signals='none', distance=1.3,
          changes=((0.3, 'left'),), expect={'changes': 1, 'end_lane': 'l'}),
    _test('V5', 5, 'No map: wait behind a parked box until a passing car is by, '
          'then overtake on the right', 'vision:T4', (('l1', 0.05), ('r2', 0.5)),
          signals='none', distance=1.0, room=(0, 1),
          expect={'overtakes': 1, 'end_lane': 'r'},
          actors=(Actor('parked', (('l2', 0.35), ('l2', 0.36)), 0.0),
                  Actor('passing', (('r1', 0.0), ('r2', 0.98)), 0.04))),
    _test('T0', 1, 'First drive: 0.4 m of lane keeping on a straight', 'T1',
          (('a', 0.05), ('a', 0.45)), signals='none'),
    _test('T1', 1, 'Lane keeping through a 0.4 m bend', 'T1',
          (('a', 0.05), ('c', 0.55)), signals='none'),
    _test('T2R', 2, 'Stop at the line, then turn right', 'T2',
          (('in', 0.05), ('r_out', 0.25)), phase_offset=17.0,
          expect={'turns': ('right',)}),
    _test('T2L', 2, 'Stop at the line, then turn left', 'T2',
          (('in', 0.05), ('l_out', 0.25)), phase_offset=17.0,
          expect={'turns': ('left',)}),
    _test('T3', 3, 'Slow to 30 in the zone, back to 50, stop on red', 'T3',
          (('a', 0.05), ('x', 0.25)), phase_offset=15.0,
          expect={'school_max': 0.062}),
    _test('T4R', 4, 'Lane change right', 'T4',
          (('l1', 0.05), ('r2', 0.8)), signals='none', expect={'changes': 1}),
    _test('T4L', 4, 'Lane change left', 'T4',
          (('r1', 0.05), ('l2', 0.8)), signals='none', expect={'changes': 1}),
    _test('T5', 5, 'Lane change past a parked box after a passing car', 'T4',
          (('l1', 0.05), ('r2', 0.5)), signals='none', expect={'changes': 1},
          actors=(Actor('parked', (('l2', 0.35), ('l2', 0.36)), 0.0),
                  Actor('passing', (('r1', 0.0), ('r2', 0.98)), 0.04))),
)  # fmt: skip

SCENARIOS = {
    s.key: s
    for s in (
        Scenario(
            'F1',
            1,
            'Lane centre keeping: one lap of the outer loop',
            (
                ('left_out_b', 0.1),
                ('top_out_b', 0.3),
                ('right_out_b', 0.3),
                ('left_out_b', 0.05),
            ),  # fmt: skip
            signals='none',
            expect={'school_max': 0.062},
        ),
        Scenario(
            'F2',
            2,
            'Stop line, right turn north to west, then left turn north to east',
            (
                ('top_in_a', 0.05),
                ('x_n_w', 0.2),
                ('top_in_a', 0.3),
                ('x_n_e', 0.3),
                ('e_eb', 0.2),
            ),  # fmt: skip
            phase_offset=17.0,
            expect={'turns': ('right', 'left'), 'gates': 2},
        ),
        Scenario(
            'F3',
            3,
            'School zone signs (30 then 50) and the west signal, straight across',
            (('bottom_a', 0.05), ('e_eb', 0.2)),
            phase_offset=0.0,
            expect={'school_max': 0.062, 'gates': 1},
        ),
        Scenario(
            'F4',
            4,
            'Lane changes: left on the west side, right on the top side',
            (('left_in_b', 0.05), ('left_out_d', 0.35), ('top_in_b', 0.5)),
            signals='none',
            expect={'changes': 2},
        ),
        Scenario(
            'F5',
            5,
            'Overtake a stopped car after a car in the other lane has passed',
            (('top_out_a', 0.05), ('right_out_c', 0.3)),
            actors=(
                Actor('parked', (('top_out_b', 0.35), ('top_out_b', 0.36)), 0.0),
                Actor('passing', (('tl_in', 0.3), ('right_in_b', 0.6)), 0.05),
                Actor('behind', (('tl_out', 0.15), ('top_out_b', 0.0)), 0.06),
            ),
            signals='none',
            expect={'overtakes': 1},
        ),
        Scenario(
            'DIN',
            1,
            'Depot entry: off the bottom lane through the gate into the aisle',
            (('bottom_b', 0.5), ('depot_aisle', 0.14)),
            signals='none',
        ),
        Scenario(
            'DOUT',
            1,
            'Depot exit: from the aisle through the gate onto the loop',
            (('depot_exit', 0.05), ('left_in_a', 0.2)),
            signals='none',
        ),
        *TEST_RUNS,
        Scenario(
            'LK5',
            1,
            'Lane keeping by the seen lines only (no map), 5 m',
            (
                ('left_out_b', 0.1),
                ('top_out_b', 0.3),
                ('right_out_b', 0.3),
                ('left_out_b', 0.05),
            ),
            signals='none',
            road='vision',
            distance=5.0,
        ),
        Scenario(
            'LK5S',
            1,
            'Lane keeping as LK5, ending at the first stop line seen',
            (
                ('left_out_b', 0.1),
                ('top_out_b', 0.3),
                ('right_out_b', 0.3),
                ('left_out_b', 0.05),
            ),
            signals='none',
            road='vision',
            distance=5.0,
            stop_line=True,
        ),
    )
}
