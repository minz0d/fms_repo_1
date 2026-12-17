"""Main Control link: rules without ROS (a stand-in for the Coordinator).

PYTHONPATH=.:../basic_drive:maps python3 -m pytest -q test_fms_link.py
"""

import json
import math
from dataclasses import dataclass
from types import SimpleNamespace

import fms_link
import g3_plan
import pytest
from amode_drive.brain import Command
from amode_drive.geometry import compose
from amode_map.export import to_dict
from amode_map.graph import RoadGraph

fms_link.USE_GAPS = 'all'  # The rules of every gap are tested here.

GRAPH = RoadGraph(to_dict())


class Controller:
    """What the link uses of g3_control.Coordinator."""

    def __init__(self):
        self.g = GRAPH
        self.n = SimpleNamespace(brain=SimpleNamespace(v=0.05))
        self.trip = self.board_odom = None
        self.seen, self.guard_doc = {}, {'armed': True}
        self.odom_speed = self.d = self.v = 0.0
        self.progress_at = self.last_tick = 0.0
        self.events, self.finished, self.refuse = [], [], ''
        self.taken = False  # The node takes a new stage at the start of its tick.
        self.out_state = 'G3'

    def event(self, event, text, **extra):
        self.events.append((event, text))

    def finish(self, reason, arrived=False):
        if self.trip is not None:
            self.trip = None
            self.finished.append((reason, arrived))

    def step(self, sense):
        if self.trip and not self.taken:
            raise ValueError('stage acknowledgement mismatch')
        state = self.out_state if self.trip else 'idle'
        return Command(0.06, 0.3, state, 'vision', [], False, {})

    def goal(self, start, target):  # As Coordinator.goal: plan, then run.
        if self.refuse:
            return self.event('reject', self.refuse)
        self.trip = g3_plan.plan(GRAPH, start, target)
        return self.trip


@pytest.fixture
def rig(monkeypatch):
    monkeypatch.setattr(fms_link, 'CORNERS', True)  # Most tests cover the corner work.
    g3, clock, odom = Controller(), [10.0], [(0.3, -0.2, 0.4)]
    box = {}

    def send_goal(target):
        box['link'].planned = g3.goal(compose(g3.board_odom, odom[0]), target)

    link = fms_link.FmsLink(
        g3,
        lambda: clock[0],
        lambda: odom[0],
        send_goal,
        lambda why: SimpleNamespace(state=why),
        lambda text: None,
    )
    box['link'] = link
    yield SimpleNamespace(g3=g3, link=link, clock=clock, odom=odom)
    g3_plan._route = link._route


def stop(place):
    return list(GRAPH.access(place))


def start(rig, a, b, name='cmd-1', via=()):
    rig.link.on_mission(
        json.dumps({'cmd': 'start', 'name': name, 'stops': [stop(a), *via, stop(b)]})
    )


def tick(rig, dt=0.1):
    rig.clock[0] += dt
    rig.g3.taken = rig.g3.trip is not None
    return rig.link.step(SimpleNamespace(t=rig.clock[0]))


def test_start_takes_the_first_stop_as_the_pose_and_runs(rig):
    start(rig, 'S8', 'S2')
    assert rig.link.status()['state'] == 'starting'
    tick(rig)
    doc = rig.link.status()
    assert (doc['state'], doc['mission'], doc['route_match']) == (
        'drive',
        'cmd-1',
        True,
    )
    # The car stands on S8: the board pose of the odometry pose is the stop.
    here = compose(rig.g3.board_odom, rig.odom[0])
    assert here == pytest.approx(rig.link.pose(tuple(stop('S8'))), abs=1e-9)
    assert rig.link.run.path.length == pytest.approx(2.18, abs=0.01)


def test_map_pose_follows_the_distance_driven_on_the_lane_centre(rig):
    start(rig, 'S8', 'S2')
    tick(rig)
    rig.g3.d = 0.30
    x, y, _ = rig.link.status()['map_pose']
    assert (x, y) == pytest.approx((1.30 - 0.30, 0.1375), abs=1e-3)


def test_stop_holds_the_same_run_and_resume_continues(rig):
    start(rig, 'S8', 'S2')
    tick(rig)
    rig.link.on_mission('{"cmd": "stop"}')
    out = tick(rig)
    assert out.state == 'held' and rig.g3.n.brain.v == 0.0
    assert rig.g3.progress_at == rig.clock[0]  # Not counted as a stall.
    assert rig.link.status()['state'] == 'held' and rig.g3.trip is not None
    rig.link.on_mission('{"cmd": "resume"}')
    assert tick(rig).state == 'G3' and rig.g3.finished == []


def test_arrival_reports_the_destination(rig):
    start(rig, 'S8', 'S2')
    tick(rig)
    rig.g3.finish('odometry target reached', True)
    doc = rig.link.status()
    assert doc['state'] == 'arrived' and doc['mission'] == 'cmd-1'
    assert doc['map_pose'][:2] == pytest.approx([0.3325, 1.455], abs=1e-3)


def test_a_failed_run_stops_and_waits_for_the_operator(rig):
    """By default (AMODE_FMS_MAX_RESTARTS=0) a failed run is not driven again."""
    start(rig, 'S8', 'S2')
    tick(rig)
    rig.g3.finish('ValueError: passed goal without odometry confirmation')
    for _ in range(10):
        tick(rig, 0.5)
    doc = rig.link.status()
    assert rig.g3.trip is None and doc['state'] == 'stuck'
    assert 'passed goal' in doc['why']
    rig.link.on_mission(json.dumps({'cmd': 'resume'}))  # The operator decides.
    tick(rig, 2.0)
    assert rig.link.status()['state'] == 'drive'


def test_an_aborted_run_starts_again_from_where_it_ended(rig, monkeypatch):
    monkeypatch.setattr(fms_link, 'MAX_RESTARTS', 2)
    start(rig, 'S8', 'S2')
    tick(rig)
    rig.g3.d = 0.40
    rig.link.status()
    rig.odom[0] = (0.7, -0.2, 0.4)  # Odometry moved on with the car.
    rig.g3.finish('LiDAR obstacle in front')
    assert rig.link.status()['state'] == 'starting'
    assert rig.link.status()['why'] == 'LiDAR obstacle in front'
    tick(rig, 0.5)
    assert rig.g3.trip is None  # Waits RETRY_S first.
    tick(rig, 0.6)
    assert rig.link.status()['state'] == 'drive'
    assert rig.link.run.path.length == pytest.approx(2.18 - 0.40, abs=0.01)


def test_refusals_are_reported_and_retried(rig):
    rig.g3.guard_doc = {'armed': False}
    start(rig, 'S8', 'S2')
    tick(rig)
    assert rig.link.status()['why'] == 'guard not armed'
    rig.g3.guard_doc, rig.g3.refuse = {'armed': True}, 'stale camera'
    tick(rig, 1.1)
    assert rig.link.status()['why'] == 'stale camera'
    rig.g3.refuse = ''
    tick(rig, 1.1)
    assert rig.link.status()['state'] == 'drive' and 'why' not in rig.link.status()


def test_new_route_while_driving_stops_then_replans_at_rest(rig):
    start(rig, 'S8', 'S2')
    tick(rig)
    rig.g3.odom_speed = 0.06
    start(rig, 'S8', 'S5', name='cmd-1')
    assert rig.g3.finished == [('FMS: new route', False)]
    tick(rig)
    assert rig.link.status()['why'] == 'still moving'
    rig.g3.odom_speed = 0.0
    tick(rig, 1.1)
    assert rig.link.status()['state'] == 'drive'


def test_goal_at_the_car_arrives_at_once(rig):
    start(rig, 'S8', 'S8')
    tick(rig)
    assert rig.link.status()['state'] == 'arrived' and rig.g3.trip is None


def test_cancel_ends_the_run(rig):
    start(rig, 'S8', 'S2')
    tick(rig)
    rig.link.on_mission('{"cmd": "cancel"}')
    assert rig.link.status() == {'state': 'idle', 'mission': None}
    assert rig.g3.trip is None
    tick(rig, 2.0)
    assert rig.g3.trip is None


def test_main_control_route_is_used_when_it_leaves_the_shortest_one(rig):
    direct = g3_plan.plan(
        GRAPH, rig.link.pose(tuple(stop('S9'))), rig.link.pose(tuple(stop('S6')))
    )
    lanes = {s.lane for s in direct.sections}
    other = next(k for k in ('right_in_a', 'right_in_b', 'top_in_c') if k not in lanes)
    start(rig, 'S9', 'S6', via=[[other, 0.05]])
    tick(rig)
    doc = rig.link.status()
    assert doc['state'] == 'drive' and doc['route_match'] is True
    run = [s.lane for s in rig.link.run.sections]
    assert other in run and run.count(other) == 1


def test_route_points_on_the_shortest_route_keep_the_controller_plan(rig):
    start(rig, 'S8', 'S2', via=[['bl_in', 0.0], ['left_in_b', 0.1]])
    tick(rig)
    assert [s.lane for s in rig.link.run.sections] == [
        'bottom_b',
        'bottom_c',
        'bottom_e',
        'bottom_f',
        'bl_in',
        'left_in_a',
        'left_in_b',
        'left_in_c',
        'left_in_d',
    ]


def test_the_tick_that_starts_a_run_does_not_drive_it_yet(rig):
    start(rig, 'S8', 'S2')
    assert tick(rig).state == 'handoff'
    assert tick(rig).state == 'G3'


def test_a_corner_is_not_taken_before_its_planned_place():
    """From S9 the depot entrance (0.82 m) looks like the bl_in corner (1.24 m)."""
    g3, seen, box = Controller(), [], {}
    g3.bend_edge = lambda sense: seen.append(sense) or ('edge', 1.0)
    odom = (0.3, -0.2, 0.4)

    def send_goal(target):
        box['link'].planned = g3.goal(compose(g3.board_odom, odom), target)

    link = fms_link.FmsLink(
        g3,
        lambda: 10.0,
        lambda: odom,
        send_goal,
        lambda why: SimpleNamespace(state=why),
        lambda text: None,
    )
    box['link'] = link
    try:
        link.on_mission(
            json.dumps({'cmd': 'start', 'name': 'c', 'stops': [stop('S9'), stop('S2')]})
        )
        link.tick(11.0)
        assert link.bend_gates == [pytest.approx(1.24, abs=0.01)]
        g3.trip = SimpleNamespace(actions=(SimpleNamespace(kind='bend'),))
        g3.index, g3.task, g3.bend_check = 0, SimpleNamespace(kind='bend'), ''
        g3.d = 0.85  # At the depot entrance.
        assert g3.bend_edge('frame') is None and seen == []
        assert g3.bend_check.startswith('FMS: corner in')
        g3.d = 1.15  # Within 0.12 m of the corner.
        assert g3.bend_edge('frame') == ('edge', 1.0) and seen == ['frame']
        g3.task, g3.d = SimpleNamespace(kind='finish'), 0.1
        assert g3.bend_edge('other') == ('edge', 1.0)
    finally:
        g3_plan._route = link._route


def test_the_depot_entrance_is_a_gap_westbound_only():
    def path(a, b):
        return g3_plan.plan(
            GRAPH,
            GRAPH.lanes[GRAPH.access(a)[0]].at(GRAPH.access(a)[1]),
            GRAPH.lanes[GRAPH.access(b)[0]].at(GRAPH.access(b)[1]),
        ).path

    (name, a, b), _, _ = fms_link.gaps_on(path('S9', 'S2'))
    assert name == 'depot_entrance'
    assert (a, b) == (pytest.approx(0.67, abs=0.02), pytest.approx(1.08, abs=0.02))
    assert fms_link.gaps_on(path('S2', 'S5')) == []  # S2 is past the opening.
    names = [g[0] for g in fms_link.gaps_on(path('S8', 'S2'))]
    assert names == ['depot_entrance', 'inner_corner', 'west_opening']
    assert fms_link.gaps_on(path('S7', 'S9')) == []  # Ends at S9, east of the entrance.


def test_pursuit_brings_the_car_back_onto_the_line():
    line = (0.0, 0.0, 0.0)
    x, y, yaw, dt = 0.0, 0.03, 0.35, 0.05  # 3 cm off and 20 degrees out.
    for _ in range(int(0.40 / 0.05 / dt)):  # 40 cm at 5 cm/s.
        v, w = fms_link.pursue_line(line, (x, y, yaw), 0.05, 0.15)
        x, y, yaw = x + v * dt * math.cos(yaw), y + v * dt * math.sin(yaw), yaw + w * dt
    assert abs(y) < 0.01 and abs(yaw) < math.radians(6)


def test_in_the_gap_the_link_steers_and_stops_still_win(rig):
    start(rig, 'S9', 'S2')
    tick(rig)
    tick(rig)
    (_, a, b) = rig.link.gaps[0]
    # Camera driving up to the gap, heading straight along odometry x.
    for i in range(30):
        rig.odom[0] = (0.3 + 0.01 * i, -0.2, 0.0)
        rig.g3.d = a - 0.30 + 0.01 * i
        assert tick(rig).state == 'G3'
    rig.odom[0] = (0.6, -0.17, 0.2)  # Swerving left as the kerb opens.
    rig.g3.d = a + 0.01
    out = tick(rig)
    assert out.state == 'fms_gap' and out.v == fms_link.GAP_SPEED and out.w < 0
    assert rig.link.status()['gap'] == 'depot_entrance'
    rig.g3.out_state = 'paused'
    assert tick(rig).state == 'paused'  # A stop from the controller is kept.
    rig.g3.out_state = 'G3'
    rig.g3.d = b + 0.01
    assert tick(rig).state == 'fms_gap'  # Straight on into the corner hold.
    assert rig.link.status()['gap'] == 'inner_corner'


def test_the_heading_through_a_gap_comes_from_the_previous_run(rig):
    """From S8 the gap starts 0.15 m out: the S9 to S8 drive gives the heading."""
    for i in range(40):  # Camera driving into S8, straight along odometry +x.
        rig.link.trail.append((0.3 + 0.01 * i, -0.2))
    rig.odom[0] = (0.69, -0.2, 0.15)  # Stopped at S8 slightly skewed.
    start(rig, 'S8', 'S2')
    tick(rig)
    tick(rig)
    assert len(rig.link.trail) >= 40
    (_, a, _) = rig.link.gaps[0]
    rig.g3.d = a + 0.01
    rig.odom[0] = (0.84, -0.2, 0.15)
    tick(rig)
    assert rig.link.line[2] == pytest.approx(0.0, abs=1e-6)  # Lane heading, not 0.15.


def test_a_car_moved_by_hand_forgets_its_trail(rig):
    rig.link.trail = [(5.0 + 0.01 * i, 5.0) for i in range(40)]
    start(rig, 'S8', 'S2')
    tick(rig)
    tick(rig)
    assert len(rig.link.trail) <= 2


def test_a_corner_exit_re_anchors_the_destination(rig):
    """Odometry rotated 4 degrees and 12 cm short: the corner puts both right."""
    from amode_drive.geometry import inverse

    start(rig, 'S9', 'S2')
    tick(rig)
    tick(rig)
    run, assumed = rig.link.run, rig.g3.board_odom
    true = compose(assumed, (0.0, 0.0, math.radians(4.0)))  # board from true odom
    goal_before = rig.g3.trip.goal
    s = 0.0
    while s < 1.80:
        rig.odom[0] = compose(inverse(true), run.path.at(s))
        rig.g3.d = s - 0.12 if s > 0.12 else 0.0
        if not rig.link.trail or math.dist(rig.link.trail[-1], rig.odom[0][:2]) > 0.01:
            rig.link.trail.append(tuple(rig.odom[0][:2]))
        rig.link.anchor()
        s += 0.005
    assert rig.link.corners == []
    want = compose(inverse(true), run.goal)
    assert math.dist(rig.g3.trip.goal[:2], want[:2]) < 0.02
    assert math.dist(goal_before[:2], want[:2]) > 0.05  # It did move.
    assert abs(math.remainder(rig.g3.trip.goal[2] - want[2], math.tau)) < math.radians(
        1
    )
    here = rig.link.s(rig.g3.d)
    assert here == pytest.approx(s, abs=0.03)  # Planned distance is right again.


def test_a_large_correction_is_not_trusted(rig):
    start(rig, 'S9', 'S2')
    tick(rig)
    tick(rig)
    c = rig.link.corners[0]
    c['before'] = math.pi
    goal = rig.g3.trip.goal
    rig.odom[0] = (0.0, 0.0, math.pi + c['turn'])  # Turn complete...
    rig.g3.d = c['anchor'] + 0.35  # ...but 0.35 m from where the plan says.
    rig.link.anchor()
    assert rig.g3.trip.goal == goal and rig.link.corners == []


@dataclass(frozen=True)
class Run:
    """The parts of the controller's Instructions the link reads and replaces."""

    actions: tuple
    goal: tuple


def drive_corner(rig, true_skew=0.0, advance_at=None):
    """Drive S9 -> S2 through bl_in on a faithful odometry; switch from the bend
    stage to the final straight when `advance_at` of the turn (rad) is done."""
    from amode_drive.geometry import inverse

    start(rig, 'S9', 'S2')
    tick(rig)
    tick(rig)
    g3, run = rig.g3, rig.link.run
    g3.trip = Run(actions=(SimpleNamespace(kind='bend'),), goal=g3.trip.goal)
    g3.index, g3.task, g3.stage_id = 0, SimpleNamespace(kind='bend'), 'bend-1'
    frame = rig.g3.board_odom
    g3.stage_yaw = compose(inverse(frame), run.path.at(0.0))[2] + true_skew
    events, s = [], 0.0
    while s < 1.90:
        rig.odom[0] = compose(inverse(frame), run.path.at(s))
        g3.d = s
        if not rig.link.trail or math.dist(rig.link.trail[-1], rig.odom[0][:2]) > 0.01:
            rig.link.trail.append(tuple(rig.odom[0][:2]))
        turned = abs(math.remainder(g3.stage_yaw - rig.odom[0][2], math.tau))
        if advance_at and g3.task.kind == 'bend' and turned >= advance_at:
            g3.index, g3.task, g3.stage_id = 1, SimpleNamespace(kind='finish'), 'fin-1'
            events.append(('advance', round(s, 3)))
        rig.link.anchor()
        s += 0.005
    return events


def inverse_of(frame):
    from amode_drive.geometry import inverse

    return inverse(frame)


def test_a_final_straight_begun_mid_corner_is_rebased_on_the_exit_lane(rig):
    events = drive_corner(rig, advance_at=math.radians(72))
    assert events and rig.g3.task.kind == 'finish'
    exit_lane = compose(inverse_of(rig.g3.board_odom), rig.link.run.path.at(1.8))[2]
    assert abs(math.remainder(rig.g3.stage_yaw - exit_lane, math.tau)) < math.radians(2)
    assert rig.link.rebased == 'fin-1'
    rig.g3.stage_id, rig.g3.stage_yaw = 'fin-2', 0.0  # A retry starts a new stage.
    rig.link.anchor()
    assert abs(math.remainder(rig.g3.stage_yaw - exit_lane, math.tau)) < math.radians(2)


def test_the_bend_stage_is_rebased_before_the_corner(rig):
    from amode_drive.geometry import inverse

    start(rig, 'S9', 'S2')
    tick(rig)
    tick(rig)
    g3, run = rig.g3, rig.link.run
    frame = g3.board_odom
    g3.trip = Run(actions=(SimpleNamespace(kind='bend'),), goal=g3.trip.goal)
    g3.index, g3.task, g3.stage_id = 0, SimpleNamespace(kind='bend'), 'bend-1'
    lane = compose(inverse(frame), run.path.at(0.5))[2]
    g3.stage_yaw = lane + math.radians(15)  # Stopped skewed at the start.
    s = 0.0
    while s < 1.15:
        rig.odom[0] = compose(inverse(frame), run.path.at(s))
        g3.d = s
        if not rig.link.trail or math.dist(rig.link.trail[-1], rig.odom[0][:2]) > 0.01:
            rig.link.trail.append(tuple(rig.odom[0][:2]))
        rig.link.anchor()
        s += 0.005
    assert abs(math.remainder(g3.stage_yaw - lane, math.tau)) < math.radians(1)


def test_a_gap_right_after_a_corner_holds_the_exit_lane_heading(rig):
    start(rig, 'S8', 'S2')
    tick(rig)
    tick(rig)
    (_, a, b) = next(g for g in rig.link.gaps if g[0] == 'west_opening')
    rig.link.exit_yaw = 1.0
    rig.g3.d = a + 0.01
    rig.odom[0] = (0.5, 0.5, 1.4)  # Already swinging toward the opening.
    out = tick(rig)
    assert out.state == 'fms_gap' and rig.link.line[2] == 1.0 and out.w < 0


def test_after_an_unanchored_corner_the_gap_holds_the_planned_lane(rig):
    """The corner was not re-anchored (turn read as 86 deg): the camera trail is
    a curve then, so the hold takes the planned lane in the run's frame."""
    start(rig, 'S8', 'S2')
    tick(rig)
    tick(rig)
    (_, a, _) = next(g for g in rig.link.gaps if g[0] == 'west_opening')
    rig.link.exit_yaw = None
    rig.link.trail = [(0.0 + 0.01 * i, 0.01 * i) for i in range(40)]  # 45 deg chord.
    lane = rig.link.run.path.at(a + 0.05)[2] - rig.link.board[2]
    rig.g3.d = a + 0.01
    rig.odom[0] = (0.4, 0.4, lane + 0.1)
    out = tick(rig)
    assert out.state == 'fms_gap' and rig.link.line[2] == pytest.approx(lane)


def test_a_hold_far_off_the_cars_heading_is_refused(rig):
    start(rig, 'S8', 'S2')
    tick(rig)
    tick(rig)
    (_, a, _) = next(g for g in rig.link.gaps if g[0] == 'west_opening')
    rig.link.corners = []  # The corner is behind the car.
    rig.link.exit_yaw = 0.0
    rig.g3.d = a + 0.01
    rig.odom[0] = (0.4, 0.4, 0.8)  # 46 degrees off the exit lane.
    out = tick(rig)
    assert out.state != 'fms_gap'
    rig.odom[0] = (0.41, 0.41, 0.2)  # The turn comes within range: now it holds.
    out = tick(rig)
    assert out.state == 'fms_gap' and rig.link.line[2] == 0.0


def test_the_inner_corner_is_driven_on_the_planned_curve(rig):
    """From the end of the depot hold the car follows the inner curve, not the
    board-edge line, even starting 1 cm off and 3 degrees out."""
    from amode_drive.geometry import inverse

    start(rig, 'S8', 'S2')
    tick(rig)
    tick(rig)
    run, frame = rig.link.run, rig.g3.board_odom
    (_, a, b) = next(g for g in rig.link.gaps if g[0] == 'inner_corner')
    rig.link.corners = []
    x, y, yaw = run.path.at(a + 0.01)
    yaw += math.radians(3)
    y += 0.01
    car = compose(inverse(frame), (x, y, yaw))  # odometry
    s, dt = a + 0.01, 0.05
    worst = 0.0
    while s < b - 0.01:
        rig.odom[0] = car
        rig.g3.d = s
        out = tick(rig, dt)
        assert out.state == 'fms_gap'
        cx, cy, cyaw = car
        car = (
            cx + out.v * dt * math.cos(cyaw),
            cy + out.v * dt * math.sin(cyaw),
            cyaw + out.w * dt,
        )
        s += out.v * dt
        bx, by, _ = compose(frame, car)
        _, off = run.path.project((bx, by))
        worst = max(worst, abs(off))
    assert worst < 0.02  # Never more than 2 cm off the inner curve.
    _, _, end_yaw = compose(frame, car)
    lane = run.path.at(s + 0.03)[2]  # The curve's heading there.
    assert abs(math.remainder(end_yaw - lane, math.tau)) < math.radians(
        15
    )  # Pursuit lag.


def test_with_amcl_an_idle_car_reports_the_lidar_position():
    g3 = Controller()
    odom = (0.3, -0.2, 0.4)
    link = fms_link.FmsLink(
        g3,
        lambda: 10.0,
        lambda: odom,
        lambda goal: None,
        lambda why: SimpleNamespace(state=why),
        lambda text: None,
        localize='amcl',
    )
    try:
        assert link.status() == {'state': 'idle', 'mission': None}  # No fix yet.
        g3.board_odom = compose((1.0, 0.1375, math.pi), inverse_of(odom))
        doc = link.status()
        assert doc['map_pose'][:2] == pytest.approx([1.0, 0.1375], abs=1e-4)
        link.on_mission(
            json.dumps({'cmd': 'start', 'name': 'c', 'stops': [stop('S9'), stop('S2')]})
        )
        assert link.at[:2] == pytest.approx((1.0, 0.1375), abs=1e-4)  # Not S9.
    finally:
        g3_plan._route = link._route


def test_gaps_are_chosen_by_setting_and_skipped_on_an_entry_turn():
    path = g3_plan.plan(
        GRAPH, GRAPH.lanes['bottom_b'].at(0.3), GRAPH.lanes['left_in_d'].at(0.2)
    ).path
    names = lambda **kw: [g[0] for g in fms_link.gaps_on(path, **kw)]  # noqa: E731
    assert names(use={'depot_entrance'}) == ['depot_entrance']
    assert names(use=set()) == []
    assert 'west_opening' not in names(use={'west_opening'}, lanes=['turn_left_to_w'])


def test_a_depot_start_begins_in_the_named_bay(rig, monkeypatch):
    """Main Control starts depot runs at the aisle; the car stands in its bay."""
    aisle = [k for k in GRAPH.lanes if k.startswith('depot')]
    assert aisle
    mission = {'cmd': 'start', 'name': 'd', 'stops': [[aisle[0], 0.0], stop('S5')]}
    monkeypatch.setattr(fms_link, 'START_BAY', 'D2')
    rig.link.on_mission(json.dumps(mission))
    assert rig.link.at == fms_link.BAYS['D2']
    monkeypatch.setattr(fms_link, 'START_BAY', '')
    rig.link.on_mission(json.dumps({**mission, 'name': 'e'}))
    assert rig.link.at == pytest.approx(rig.link.pose((aisle[0], 0.0)))


def test_distance_along_the_road_starts_after_the_depot_exit(rig):
    """The exit arcs count as driven, but the planned road begins where they end."""
    start(rig, 'S8', 'S2')
    tick(rig)
    g3 = rig.g3
    park, rest = SimpleNamespace(kind='park'), SimpleNamespace(kind='finish')
    g3.trip = Run(actions=(park, rest), goal=g3.trip.goal)
    g3.index, g3.d = 0, 0.0
    for d in (0.1, 0.25, 0.42):  # Driving the exit arcs.
        g3.d = d
        tick(rig)
        assert rig.link.s(g3.d) == pytest.approx(0.0)
    g3.index = 1  # Exit done: camera driving from the bottom lane.
    g3.d = 0.52
    tick(rig)
    assert rig.link.s(g3.d) == pytest.approx(0.10)


def test_a_stage_retried_too_often_stops_the_car_and_reports_stuck(rig):
    """The controller's retries creep on blind; the third one ends the run."""
    start(rig, 'S8', 'S2')
    tick(rig)
    g3 = rig.g3
    g3.index = 2
    for n in (1, 2):
        g3.retry_n = n
        tick(rig)
        assert rig.link.status()['state'] == 'drive'
    g3.retry_n = 3
    out = tick(rig)
    doc = rig.link.status()
    assert (out.state, doc['state'], g3.trip) == ('stuck', 'stuck', None)
    assert doc['why'].startswith('3 retries')
    for _ in range(40):  # Stuck: the link does not start the run again.
        tick(rig, 0.5)
    assert g3.trip is None and rig.link.status()['state'] == 'stuck'
    rig.link.on_mission(json.dumps({'cmd': 'resume'}))  # The operator decides.
    tick(rig, 2.0)
    assert rig.link.status()['state'] in ('starting', 'drive')


def test_retries_on_different_stages_are_counted_apart(rig):
    start(rig, 'S8', 'S2')
    tick(rig)
    g3 = rig.g3
    for n, stage in ((1, 1), (2, 1), (3, 2), (4, 2), (5, 3)):
        g3.index, g3.retry_n = stage, n
        tick(rig)
    assert rig.link.status()['state'] == 'drive'


def test_a_run_that_keeps_failing_is_not_started_a_third_time(rig, monkeypatch):
    monkeypatch.setattr(fms_link, 'MAX_RESTARTS', 2)
    start(rig, 'S8', 'S2')
    for attempt in range(3):
        tick(rig)
        assert rig.g3.trip is not None, attempt
        rig.link.finish('ValueError: through outlet missing')
        tick(rig, fms_link.RETRY_S + 0.1)
    doc = rig.link.status()
    assert doc['state'] == 'stuck' and 'through outlet missing' in doc['why']


def test_corner_corrections_are_off_by_default(rig, monkeypatch):
    """z20 handles stops itself: with AMODE_FMS_CORNERS unset the goal is untouched."""
    monkeypatch.setattr(fms_link, 'CORNERS', False)
    calls = []
    monkeypatch.setattr(rig.link, 'anchor', lambda: calls.append(1))
    start(rig, 'S8', 'S2')
    for _ in range(5):
        tick(rig)
    assert calls == []


def test_once_keeps_the_amcl_fix_after_amcl_stops(rig):
    """localize='once': fix at rest from AMCL, AMCL stopped, the run starts there."""
    link, g3 = rig.link, rig.g3
    link.localize = 'once'
    here = fms_link.FmsLink.pose(link, stop('S8'))
    g3.board_odom = fms_link.compose(
        (here[0] + 0.03, here[1], here[2]), fms_link.inverse(rig.odom[0])
    )
    g3.seen['tf'] = rig.clock[0]  # AMCL's map -> odom, fresh.
    doc = link.status()
    assert link.fixed and doc['map_pose'][0] == pytest.approx(here[0] + 0.03)
    rig.clock[0] += 5.0  # AMCL stopped: no new map -> odom.
    assert link.status()['map_pose'][0] == pytest.approx(here[0] + 0.03)
    start(rig, 'S8', 'S2')  # Main Control says S8; the LiDAR fix is 3 cm on.
    tick(rig)
    assert link.status()['state'] == 'drive'
    assert fms_link.compose(g3.board_odom, rig.odom[0])[0] == pytest.approx(
        here[0] + 0.03
    )
    assert not link.fixed  # Later starts come from the arrival.


def test_once_without_a_fix_starts_from_main_control(rig):
    link, g3 = rig.link, rig.g3
    link.localize = 'once'
    start(rig, 'S8', 'S2')
    tick(rig)
    here = fms_link.FmsLink.pose(link, stop('S8'))
    assert fms_link.compose(g3.board_odom, rig.odom[0])[:2] == pytest.approx(here[:2])
