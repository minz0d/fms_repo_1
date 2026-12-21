"""Main Control link for the G3 controller (AMODE_FMS=1).

The vehicle agent of the team repository speaks to the driving brain in JSON on
/amode/mission and reads /amode/drive_status. With this link the G3 controller
answers that protocol, so Main Control dispatches a car that drives with the
camera controller:

    {"cmd": "start", "name": "cmd-7", "stops": [[lane, s], ..., [lane, s]]}
        The first stop is where the agent believes the car stands, the last is
        the destination, the ones between are Main Control's route. The car must
        stand on its lane, facing along it.
    {"cmd": "stop"} / {"cmd": "resume"}   hold in place and continue the same run
    {"cmd": "cancel"}                      end the run

Status adds: state (idle, starting, drive, held, arrived), mission, map_pose
(board metres on the planned centreline, from the distance driven), why.

Nothing in g3_control.py is edited: the link wraps finish, step and event of the
one Coordinator and the planner's route search. AMODE_FMS_LOCALIZE picks the start
pose: fms (default) the first stop of Main Control's route; amcl the AMCL map pose
(AMCL keeps running); once the last AMCL fix taken at rest, kept after AMCL is
stopped for driving (its extra LiDAR stream caused stale odometry over Wi-Fi), then
each run starts where the previous one arrived. Locate again after moving the car.
"""

from __future__ import annotations

import json
import math
import os
from dataclasses import replace

import g3_plan
from amode_drive.geometry import compose, inverse

RETRY_S = 1.0  # Between two attempts to start a run that was refused.
REST = 0.018  # Same rest limit as Coordinator.goal.
SAME_PLACE_M = 0.06  # The planner refuses a goal this close to the start.
# A corner is accepted only this close before its planned start. On the bottom road
# the depot entrance curves right like the bl_in corner, 0.35 m before it; the
# controller's own runs join that road west of the entrance (depot exit, x 0.74).
BEND_EARLY_M = float(os.environ.get('AMODE_FMS_BEND_EARLY_M', '0.12'))
# Unpainted gaps where the camera loses the lane: the run holds its line on
# odometry. Board metres (x0, x1, y0, y1) and the heading driven through them.
# Depot entrance on the bottom road, westbound: the right kerb opens into the
# depot; the hold ends at x 0.74, where the controller's depot exits join the road.
GAPS = {
    # name: ((x0, x1, y0, y1), heading driven, heading tolerance, mode). 'line' holds
    # a straight line; 'path' follows the planned path from where the gap begins.
    'depot_entrance': ((0.74, 1.15, 0.08, 0.20), math.pi, math.radians(30), 'line'),
    # The bottom lane splits at x 0.58 into the inner and the outer curve; the camera
    # follows the board-edge line into the outer one. Follow the planned inner curve.
    'inner_corner': (
        (0.30, 0.74, 0.08, 0.36),
        0.75 * math.pi,
        math.radians(50),
        'path',
    ),
    # Left road northbound: the inner kerb opens onto the west road, and the
    # connector arcs to and from it (y 0.573 and 1.262) leave right after the corner.
    'west_opening': ((0.25, 0.42, 0.36, 1.28), math.pi / 2, math.radians(30), 'line'),
}
# Gaps in use (AMODE_FMS_GAPS, comma list; 'all' or 'none'). A gap is skipped on a
# run whose route turns off the loop inside it (the controller's own entry turn).
USE_GAPS = os.environ.get('AMODE_FMS_GAPS', 'depot_entrance')
# The depot bay the car is parked in when a run starts in the depot (fms start
# mode): board metres and heading, as g3_control.BAYS (facing the centre aisle).
START_BAY = os.environ.get('AMODE_FMS_BAY', '').strip().upper()
BAYS = {
    'D1': (0.5825, 0.5725, 0.0),
    'D2': (0.9775, 0.5725, math.pi),
    'D3': (0.5825, 0.3825, 0.0),
    'D4': (0.9775, 0.3825, math.pi),
}
GAP_SKIP_IF = {'west_opening': ('turn_left_to_w',), 'depot_entrance': ('depot_in',)}
GAP_SPEED = 0.05  # m/s through a gap.
GAP_AHEAD = 0.15  # Pure-pursuit look-ahead, metres.
GAP_TRAIL = 0.25  # Heading through the gap: the last 0.25 m driven on the camera.
GAP_TURN_MAX = math.radians(25)  # A hold heading further off than this is refused.
# The trail carries over from the previous run (S9 to S8 gives the S8 start its
# heading) unless the car moved more than this without driving.
TRAIL_JUMP = 0.05
# Corner re-anchoring: the controller stops on odometry measured from the start of
# the run, which drifts round a loop. At each corner exit the car's place is known
# (the end of the curve) and its heading is the lane heading before the corner
# plus the turn the gyro measured, so the run's destination is moved to match.
ANCHOR_LEFT = math.radians(8.0)  # Anchor when this much of the turn is left.
ANCHOR_MAX_M = 0.3  # A larger along-track correction is treated as a mistake.
# Where the car really is when its turn ends, relative to the curve (m).
ANCHOR_SHIFT_M = float(os.environ.get('AMODE_FMS_ANCHOR_SHIFT_M', '0'))
# The controller measures a corner's turn, and the drift on the straight after it,
# from the heading the car had when that stage began: a stop slightly skewed, or the
# middle of the previous corner. The link re-bases each 'bend' stage on the lane
# heading just before its corner, and each stage after a corner on the exit lane.
REBASE_KINDS = ('bend', 'finish')
# Corner re-anchoring and stage heading resets (built for z7, which had no stop
# logic). z20 snaps goals to stops and judges arrival itself, so they are off by
# default: a wrong match moved the S5 stop by 0.30 m on 2026-12-17.
CORNERS = os.environ.get('AMODE_FMS_CORNERS', '0') == '1'
# The controller retries a failed stage from where the car stands (c2.27w), and the
# link starts a failed run again. Both creep on blind; after these limits the link
# stops the car and reports it stuck, and Main Control's operator decides.
MAX_STAGE_RETRIES = int(os.environ.get('AMODE_FMS_MAX_RETRIES', '2'))
MAX_RESTARTS = int(os.environ.get('AMODE_FMS_MAX_RESTARTS', '0'))
# Outputs the hold leaves alone: stops, hand-overs and the controller's own aborts.
KEEP = frozenset(
    {
        'aborted',
        'arrived',
        'blocked',
        'handoff',
        'paused',
        'retry_wait',
        'held',
        'park_step',
        'park_turned',
        'stop_line',
        'idle',
        'stuck',
    }
)


def merged(legs):
    """Join two straight legs that meet on one lane, so a route point inside a
    lane never splits its action in two."""
    out = []
    for leg in legs:
        (source, a), (key, b), side = leg
        if out:
            (s0, a0), (k0, b0), side0 = out[-1]
            if (
                not side
                and not side0
                and s0 == k0 == source == key
                and abs(b0 - a) < 1e-6
            ):
                out[-1] = ((s0, a0), (key, b), 0)
                continue
        if side or b - a > 1e-6 or source != key:
            out.append(leg)
    return out


def gaps_in_use():
    if USE_GAPS.strip() == 'all':
        return set(GAPS)
    return {g.strip() for g in USE_GAPS.split(',') if g.strip() in GAPS}


def gaps_on(path, step=0.01, lanes=(), use=None):
    """(name, from m, to m) of the path inside each gap, driven the gap's way."""
    use = gaps_in_use() if use is None else use
    found = []
    for name, ((x0, x1, y0, y1), heading, tolerance, _) in GAPS.items():
        if name not in use or set(GAP_SKIP_IF.get(name, ())) & set(lanes):
            continue
        inside = []
        s = 0.0
        while s <= path.length:
            x, y, yaw = path.at(s)
            ahead = abs(math.atan2(math.sin(yaw - heading), math.cos(yaw - heading)))
            if x0 <= x <= x1 and y0 <= y <= y1 and ahead < tolerance:
                inside.append(s)
            s += step
        if inside:
            found.append((name, inside[0], inside[-1]))
    return found


def trail_heading(trail, odom, back=0.20, least=0.08):
    """Direction of travel over the last `back` metres of camera driving."""
    far = None
    for px, py in reversed(trail):
        d = math.dist((px, py), odom[:2])
        if d >= least:
            far = (px, py)
        if d >= back:
            break
    if far is None:
        return None
    return math.atan2(odom[1] - far[1], odom[0] - far[0])


def gap_line(trail, odom):
    """Line through the car with the heading of its last GAP_TRAIL metres."""
    x, y, yaw = odom
    for px, py in reversed(trail):
        if math.dist((px, py), (x, y)) >= GAP_TRAIL:
            return x, y, math.atan2(y - py, x - px)
    return x, y, yaw


def pursue_line(line, odom, speed, ahead):
    """Pure pursuit to the point `ahead` metres along the line past the car."""
    lx, ly, heading = line
    x, y, yaw = odom
    c, s = math.cos(heading), math.sin(heading)
    along = (x - lx) * c + (y - ly) * s
    tx, ty = lx + (along + ahead) * c, ly + (along + ahead) * s
    dx, dy = tx - x, ty - y
    fx = dx * math.cos(yaw) + dy * math.sin(yaw)
    fy = -dx * math.sin(yaw) + dy * math.cos(yaw)
    curvature = 2.0 * fy / max(fx * fx + fy * fy, 1e-6)
    return speed, max(-0.6, min(0.6, speed * curvature))


def corners_on(run, graph, step=0.005):
    """Each corner of the run: planned start and end, the turn, the lane heading
    before it, and the distance where all but ANCHOR_LEFT of the turn is done."""
    corners = []
    for sec in run.sections:
        if graph.lanes[sec.lane].road != 'loop_corner' or sec.end - sec.start < 0.05:
            continue
        # Headings of the straights either side; the curve's own chords are coarse.
        heading = run.path.at(max(0.0, sec.start - 0.02))[2]
        exit_heading = run.path.at(sec.end + 0.02)[2]
        turn = math.atan2(
            math.sin(exit_heading - heading), math.cos(exit_heading - heading)
        )
        anchor = sec.end
        s = sec.start
        while s <= sec.end:
            yaw = run.path.at(s)[2]
            done = math.atan2(math.sin(yaw - heading), math.cos(yaw - heading))
            if abs(done) >= abs(turn) - ANCHOR_LEFT:
                anchor = s
                break
            s += step
        corners.append(
            dict(
                n=len(corners),
                start=sec.start,
                end=sec.end,
                turn=turn,
                heading=heading,
                anchor=anchor,
                before=None,
            )
        )
    return corners


class FmsLink:
    def __init__(self, g3, now, odom, send_goal, stationary, log=print, localize='fms'):
        self.g3, self.now, self.odom = g3, now, odom
        self.send_goal, self.stationary, self.log = send_goal, stationary, log
        self.localize = localize
        self.mission = None
        self.stops = ()
        self.state = 'idle'
        self.paused = False
        self.why = ''
        self.next_try = 0.0
        self.restarts = 0  # Runs the link started again on this mission.
        self.retry_seen, self.retry_stage, self.stage_retries = 0, None, 0
        self.at = None  # Best board pose: on the lane centre.
        # localize='once': the last AMCL fix taken at rest, kept after AMCL stops.
        self.fixed, self.own_tf = False, -math.inf
        self.planned = self.run = None  # g3_plan.Trip of the last plan, of this run.
        self.route_match = True
        self.last_event = None
        self._finish, self._step, self._event = g3.finish, g3.step, g3.event
        g3.finish, g3.step, g3.event = self.finish, self.step, self.event
        self._route = g3_plan._route
        g3_plan._route = self.route
        self.bend_gates = []  # Planned start of each corner of this run (m driven).
        self.gaps = []  # (name, from m, to m) driven of this run.
        self.trail = []  # Odometry (x, y) on the camera, newest last.
        self.line = None  # (x, y, heading) in odometry while in a gap.
        self.in_gap = ''
        self.corners = []  # Dicts per corner of this run (see corners_on).
        self.s0 = self.d0 = 0.0  # Planned distance s = s0 + (driven d - d0).
        self.exit_yaw = None  # Odometry heading of the lane after the last corner.
        self.board = None  # Board pose = board . odometry pose, for this run.
        self.corner_ends = []  # Planned end of each corner of this run.
        self.rebased = ''  # Stage id whose reference heading the link set.
        self.assist = None  # fms_assist.Assist: AMCL monitor, entry and RPP.
        self.nav = None  # fms_horizon.Navigator: events ahead, speed advice.
        self.traffic = None  # fms_traffic.Traffic: distance to the robot ahead.
        for name in ('bend_edge', 'dash_edge'):
            if hasattr(g3, name):
                setattr(g3, name, self.gated(getattr(g3, name)))

    def pose(self, stop):
        lane, s = stop
        return tuple(self.g3.g.lanes[lane].at(s))

    def on_mission(self, text):
        try:
            doc = json.loads(text)
            cmd = doc.get('cmd')
        except (ValueError, AttributeError):
            return
        if cmd == 'start':
            try:
                stops = tuple((str(k), float(s)) for k, s in doc['stops'])
                if len(stops) < 2 or any(k not in self.g3.g.lanes for k, _ in stops):
                    raise ValueError('unknown lane or fewer than two stops')
            except (KeyError, TypeError, ValueError) as exc:
                self.log(f'FMS start ignored: {exc}')
                return
            self.mission, self.stops = str(doc.get('name') or 'fms'), stops
            self.state, self.why, self.next_try = 'starting', '', 0.0
            self.restarts = 0
            # With AMCL (or a kept 'once' fix) the LiDAR position is the start.
            if self.localize == 'fms' or (self.localize == 'once' and not self.fixed):
                self.at = self.pose(stops[0])
                if START_BAY in BAYS and stops[0][0].startswith('depot'):
                    # Main Control starts depot runs at the aisle; the controller
                    # exits from the bay itself (g3_control.c227z_depot).
                    self.at = BAYS[START_BAY]
            if self.g3.trip is not None:
                self._finish(
                    'FMS: new route'
                )  # Stop first; the new run starts at rest.
        elif cmd in ('stop', 'resume'):
            self.paused = cmd == 'stop'
            if cmd == 'resume' and self.state == 'stuck':
                # The operator put the car right: try the run again from here.
                self.state, self.why, self.next_try = 'starting', '', 0.0
                self.restarts = 0
        elif cmd == 'cancel':
            self.mission, self.state, self.why = None, 'idle', ''
            if self.g3.trip is not None:
                self._finish('FMS cancel')

    def route(self, graph, origin, goal):
        """Main Control's route when the controller's own shortest route leaves it."""
        direct = self._route(graph, origin, goal)
        via = [p for p in self.stops[1:-1] if p[0] in graph.lanes]
        used = {key for (source, _), (key, _), _ in direct} | {direct[0][0][0]}
        self.route_match = all(lane in used for lane, _ in via)
        if self.state != 'starting' or self.route_match:
            return direct
        try:
            legs, here = [], origin
            for point in (*via, goal):
                legs += self._route(graph, here, point)
                here = point
        except ValueError as exc:
            self.log(f'FMS route not drivable ({exc}); using the direct route')
            return direct
        self.route_match = True
        return merged(legs)

    def gated(self, look):
        """Ignore corner evidence before the planned corner (BEND_EARLY_M)."""

        def wrapped(sense):
            g3 = self.g3
            task = getattr(g3, 'task', None)
            if self.mission is not None and task is not None and task.kind == 'bend':
                number = sum(a.kind == 'bend' for a in g3.trip.actions[: g3.index])
                if number < len(self.bend_gates):
                    if self.s(g3.d) < self.bend_gates[number] - BEND_EARLY_M:
                        left = self.bend_gates[number] - self.s(g3.d)
                        g3.bend_check = f'FMS: corner in {left:.2f} m'
                        return None
            return look(sense)

        return wrapped

    def event(self, event, text, **extra):
        self.last_event = (event, text)
        return self._event(event, text, **extra)

    def finish(self, reason, arrived=False):
        active = self.g3.trip is not None
        self._finish(reason, arrived)
        if not active or self.mission is None or self.state not in ('drive', 'held'):
            return
        if arrived:
            self.state, self.why = 'arrived', ''
            self.at = self.pose(self.stops[-1])
        elif self.restarts >= MAX_RESTARTS:
            self.state, self.why = 'stuck', f'{self.restarts + 1} runs failed: {reason}'
            self.log(f'FMS: stuck, not starting again ({reason})')
        else:  # Try again from where the run ended, once the car stands.
            self.restarts += 1
            self.state, self.why = 'starting', reason
            self.next_try = self.now() + RETRY_S

    def step(self, sense):
        g3 = self.g3
        idle = g3.trip is None
        self.tick(sense.t)
        if idle and g3.trip is not None:
            return self.stationary('handoff')  # The node takes the stage next tick.
        if g3.trip is not None and self.mission is not None and self.paused:
            g3.v = 0.0
            if getattr(g3.n, 'brain', None) is not None:
                g3.n.brain.v = 0.0
            g3.progress_at = g3.last_tick = sense.t  # A hold is not a stall.
            return self.stationary('held')
        if self.parking():
            self.d0 = g3.d  # The planned road starts where the depot exit ends.
        if self.retried_too_often():
            return self.stationary('stuck')
        out = self.hold_gap(sense, self._step(sense))
        if self.assist is not None:
            out = self.assist.apply(sense, out)
        if self.traffic is not None:
            here = self.nav.place() if self.nav is not None else self.s(self.g3.d)
            out = self.traffic.apply(sense, out, here)
        if self.nav is not None:
            out = self.nav.apply(sense, out)
        if CORNERS:
            self.anchor()
        return out

    def retried_too_often(self):
        """Stop the run when the controller retries one stage more than allowed."""
        g3 = self.g3
        if g3.trip is None or self.mission is None:
            return False
        n = getattr(g3, 'retry_n', 0)
        if n == self.retry_seen:
            return False
        self.retry_seen = n
        stage = getattr(g3, 'index', 0)
        same = stage == self.retry_stage
        self.stage_retries = self.stage_retries + 1 if same else 1
        self.retry_stage = stage
        if self.stage_retries <= MAX_STAGE_RETRIES:
            return False
        kind = getattr(getattr(g3, 'task', None), 'kind', '?')
        last = self.last_event[1] if self.last_event else ''
        self._finish(f'FMS: stuck after {self.stage_retries} retries of {kind}')
        self.state = 'stuck'
        self.why = f'{self.stage_retries} retries of {kind}: {last}'
        self.log(f'FMS: stuck, stopped after {self.stage_retries} retries of {kind}')
        return True

    def parking(self):
        """True while the controller drives its depot exit (g3_control.c227z_park).

        The exit arcs count in the controller's driven distance, but the planned
        road starts where they end, so the link's distance starts there too."""
        g3 = self.g3
        if g3.trip is None or self.mission is None:
            return False
        actions, index = getattr(g3.trip, 'actions', ()), getattr(g3, 'index', 0)
        return index < len(actions) and actions[index].kind == 'park'

    def hold_gap(self, sense, out):
        """Through a gap, steer along the line the camera was driving."""
        g3, odom = self.g3, self.odom()
        if g3.trip is None or self.mission is None or odom is None:
            self.line, self.in_gap = None, ''
            return out
        here = self.s(g3.d)
        gap = next((g for g in self.gaps if g[1] <= here <= g[2]), None)
        if gap is None:
            if self.in_gap:
                self.log(f'FMS: {self.in_gap} passed at {here:.2f} m')
            self.line, self.in_gap = None, ''
            if not self.trail or math.dist(self.trail[-1], odom[:2]) > 0.01:
                self.trail = (self.trail + [tuple(odom[:2])])[-60:]
            return out
        if out.estop or out.state in KEEP:
            return out
        if self.in_gap not in (gap[0], '?' + gap[0]):
            if self.in_gap and not self.in_gap.startswith('?'):
                self.log(f'FMS: {self.in_gap} passed at {here:.2f} m')
            self.line = None
        if GAPS[gap[0]][3] == 'path':
            return self.follow_path(gap, here, odom, out)
        if self.line is None:
            self.line = self.gap_heading(gap, odom)
            if self.line is None:  # Still turning, or no heading yet: try next tick.
                if self.in_gap != '?' + gap[0]:
                    self.log(f'FMS: {gap[0]}: waiting for a trustworthy heading')
                self.in_gap = '?' + gap[0]
                return out
            self.in_gap = gap[0]
            self.log(f'FMS: {gap[0]} from {here:.2f} to {gap[2]:.2f} m on odometry')
        v, w = pursue_line(self.line, odom, GAP_SPEED, GAP_AHEAD)
        return replace(out, v=v, w=w, state='fms_gap', source='odometry')

    def follow_path(self, gap, here, odom, out):
        """Pure pursuit on the planned path, in a frame set where the gap begins
        (the car on the lane centre there, facing along it)."""
        if self.line is None:
            self.line = compose(self.run.path.at(max(here, gap[1])), inverse(odom))
            self.in_gap = gap[0]
            self.log(
                f'FMS: {gap[0]} from {here:.2f} to {gap[2]:.2f} m on the planned path'
            )
        ahead = min(here + GAP_AHEAD, self.run.path.length)
        tx, ty, _ = compose(inverse(self.line), self.run.path.at(ahead))
        x, y, yaw = odom
        dx, dy = tx - x, ty - y
        fx = dx * math.cos(yaw) + dy * math.sin(yaw)
        fy = -dx * math.sin(yaw) + dy * math.cos(yaw)
        w = GAP_SPEED * 2.0 * fy / max(fx * fx + fy * fy, 1e-6)
        return replace(
            out,
            v=GAP_SPEED,
            w=max(-0.6, min(0.6, w)),
            state='fms_gap',
            source='odometry',
        )

    def gap_heading(self, gap, odom):
        """Line to hold through a gap: the exit lane of a corner just driven, else the
        planned lane in this run's frame, else the camera trail. None when the car
        already points too far off it (better to leave it to the camera)."""
        here = self.s(self.g3.d)
        curved = any(here - 0.5 < end <= here + 0.05 for end in self.corner_ends)
        if self.exit_yaw is not None:
            heading = self.exit_yaw
        elif not curved:  # The camera's own straight driving.
            heading = gap_line(self.trail, odom)[2]
        elif self.board is not None and self.run is not None:
            heading = self.run.path.at(gap[1] + 0.05)[2] - self.board[2]
        else:
            return None
        off = math.atan2(math.sin(odom[2] - heading), math.cos(odom[2] - heading))
        if abs(off) > GAP_TURN_MAX:
            return None
        return odom[0], odom[1], heading

    def s(self, driven):
        """Planned distance along this run for the odometry distance driven."""
        return self.s0 + (driven - self.d0)

    def rebase(self, heading, why):
        """Set the current stage's reference heading (once per stage)."""
        g3 = self.g3
        stage = getattr(g3, 'stage_id', '')
        if stage == self.rebased or getattr(g3, 'task', None) is None:
            return
        if g3.task.kind not in REBASE_KINDS:
            return
        g3.stage_yaw = heading
        self.rebased = stage
        self.log(f'FMS: {g3.task.kind} stage heading set from {why}')

    def anchor(self):
        """Corner handling: stage headings, then re-anchoring at the corner exit."""
        g3, odom = self.g3, self.odom()
        if g3.trip is None or self.mission is None or odom is None:
            return
        c = self.corners[0] if self.corners else None
        task = getattr(g3, 'task', None)
        if task is not None and task.kind == 'bend' and c is not None:
            done = sum(a.kind == 'bend' for a in g3.trip.actions[: g3.index])
            if done == c['n'] and c['before'] is not None:
                self.rebase(c['before'], 'the lane before the corner')
        if self.exit_yaw is not None:
            self.rebase(self.exit_yaw, 'the lane after the corner')
        if c is None:
            return
        here = self.s(g3.d)
        if here > c['end'] + 0.4:
            self.corners.pop(0)
            self.log(f'FMS: corner at {c["start"]:.2f} m passed without re-anchoring')
            return
        if c['before'] is None:
            if here >= c['start'] - 0.12:
                c['before'] = trail_heading(self.trail, odom)
                if c['before'] is None:
                    self.corners.pop(0)
                    self.log('FMS: no straight before the corner; not re-anchoring')
                else:
                    self.exit_yaw = None
                    self.rebased = ''
            return
        turned = math.atan2(
            math.sin(odom[2] - c['before']), math.cos(odom[2] - c['before'])
        )
        if abs(turned) < abs(c['turn']) - ANCHOR_LEFT or turned * c['turn'] < 0:
            return
        self.corners.pop(0)
        self.exit_yaw = c['before'] + c['turn']
        still = task is not None and task.kind == 'bend'
        still = (
            still
            and sum(a.kind == 'bend' for a in g3.trip.actions[: g3.index]) == c['n']
        )
        # The stage still taking this corner keeps its heading; any later one gets the
        # exit lane's, including a final straight that began before the turn was done.
        self.rebased = getattr(g3, 'stage_id', '') if still else ''
        self.rebase(self.exit_yaw, 'the lane after the corner')
        if abs(here - c['anchor']) > ANCHOR_MAX_M:
            self.log(f'FMS: corner re-anchor skipped ({here - c["anchor"]:+.2f} m)')
            return
        x, y, _ = self.run.path.at(c['anchor'] + ANCHOR_SHIFT_M)
        board = compose((x, y, c['heading'] + turned), inverse(odom))
        g3.trip = replace(g3.trip, goal=compose(inverse(board), self.run.goal))
        self.board = board
        self.log(f'FMS: re-anchored at corner exit, {here - c["anchor"]:+.2f} m along')
        self.s0, self.d0 = c['anchor'] + ANCHOR_SHIFT_M, g3.d

    def tick(self, now):
        if self.state == 'starting' and self.g3.trip is None and now >= self.next_try:
            self.next_try = now + RETRY_S
            self.why = self.start(now) or ''

    def start(self, now):
        """Start the run; return why not, or None when it runs or has arrived."""
        g3, odom = self.g3, self.odom()
        if odom is None:
            return 'no odometry'
        if getattr(g3, 'odom_speed', 0.0) > REST:
            return 'still moving'
        if g3.guard_doc.get('armed') is not True:
            return 'guard not armed'
        goal = self.pose(self.stops[-1])
        if self.localize != 'amcl':
            g3.board_odom = compose(self.at, inverse(odom))
            g3.seen['tf'] = self.own_tf = now
        elif g3.board_odom is None:
            return 'waiting for AMCL'
        if math.dist(compose(g3.board_odom, odom)[:2], goal[:2]) < SAME_PLACE_M:
            self.state, self.at = 'arrived', goal
            return None
        if self.assist is not None and (why := self.assist.start_refusal()):
            return why
        self.planned = self.last_event = None
        board = g3.board_odom
        self.send_goal(goal)
        if g3.trip is None:
            return (self.last_event or ('', 'not started'))[1]
        self.state, self.run = 'drive', self.planned
        self.fixed = False  # The next start comes from this run's arrival.
        self.retry_seen = getattr(g3, 'retry_n', 0)
        self.retry_stage, self.stage_retries = None, 0
        self.board = board
        self.bend_gates = [
            s.start
            for s in self.run.sections
            if g3.g.lanes[s.lane].road == 'loop_corner'
        ]
        self.gaps = gaps_on(self.run.path, lanes=[s.lane for s in self.run.sections])
        self.corners = corners_on(self.run, g3.g)
        self.corner_ends = [c['end'] for c in self.corners]
        self.s0 = self.d0 = 0.0
        self.exit_yaw, self.rebased = None, ''
        if self.trail and math.dist(self.trail[-1], odom[:2]) > TRAIL_JUMP:
            self.trail = []  # Moved by hand: the old heading no longer applies.
        self.line, self.in_gap = None, ''
        if self.assist is not None:
            self.assist.reset()
        if self.nav is not None:
            self.nav.reset()
        return None

    def lidar_fresh(self):
        """An AMCL map -> odom fix newer than the link's own, within 0.85 s."""
        g3 = self.g3
        seen = getattr(g3, 'seen', {}).get('tf', -math.inf)
        return (
            getattr(g3, 'board_odom', None) is not None
            and seen > self.own_tf
            and 0.0 <= self.now() - seen <= 0.85
        )

    def status(self):
        g3 = self.g3
        if self.state == 'drive' and g3.trip is not None and self.run is not None:
            here = max(0.0, min(self.s(g3.d), self.run.path.length))
            self.at = tuple(self.run.path.at(here))
        idle = g3.trip is None and self.state != 'drive'
        lidar = self.localize == 'amcl' and getattr(g3, 'board_odom', None) is not None
        if self.localize == 'once' and idle and self.lidar_fresh():
            lidar = self.fixed = True  # Kept when AMCL is stopped for driving.
        if idle and lidar and self.odom() is not None:
            # Standing still with an AMCL fix: report where the LiDAR says the car is,
            # so Main Control and the agent never work from a guessed position.
            self.at = tuple(compose(g3.board_odom, self.odom()))
        if self.mission is None:
            doc = {'state': 'idle', 'mission': None}
            if idle and (lidar or self.fixed) and self.at is not None:
                doc['map_pose'] = [round(v, 4) for v in self.at]
            return doc
        held = self.state == 'drive' and self.paused
        doc = {
            'state': 'held' if held else self.state,
            'mission': self.mission,
            'route_match': self.route_match,
        }
        if self.at is not None:
            doc['map_pose'] = [round(v, 4) for v in self.at]
        if self.why:
            doc['why'] = self.why
        if self.in_gap and not self.in_gap.startswith('?'):
            doc['gap'] = self.in_gap
        if self.assist is not None:
            doc.update(self.assist.status())
        if self.nav is not None:
            doc.update(self.nav.status())
        if self.traffic is not None:
            doc.update(self.traffic.status())
        return doc


def attach(node):
    """Connect the link to the running brain node (called once from brain_node)."""
    import g3_control
    from geometry_msgs.msg import PoseStamped

    def send_goal(goal):
        x, y, yaw = compose(g3_control.FIELD, goal)
        msg = PoseStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = node.get_clock().now().to_msg()
        msg.pose.position.x, msg.pose.position.y = float(x), float(y)
        msg.pose.orientation.z, msg.pose.orientation.w = (
            math.sin(yaw / 2),
            math.cos(yaw / 2),
        )
        node.g3.goal(msg)

    link = FmsLink(
        node.g3,
        node.now,
        lambda: node.odom.latest,
        send_goal,
        g3_control.stationary,
        node.get_logger().info,
        os.environ.get('AMODE_FMS_LOCALIZE', 'fms'),
    )
    plan = g3_control.plan

    def remembered(*args, **kwargs):
        link.planned = plan(*args, **kwargs)
        return link.planned

    g3_control.plan = remembered
    link.assist = assist(node, link, g3_control.BOARD)
    link.nav = navigator(node, link)
    link.traffic = traffic(node, link)
    node.get_logger().info(f'FMS link on | start pose from {link.localize}')
    return link


def assist(node, link, board):
    """AMCL pose for fms_assist: map -> odom (/tf), its spread (/amcl_pose) and
    the wheel odometry (/odom_wheel when the G3 processes read the fused one)."""
    import fms_assist
    from geometry_msgs.msg import PoseWithCovarianceStamped
    from nav_msgs.msg import Odometry
    from rclpy.qos import qos_profile_sensor_data as sd
    from tf2_msgs.msg import TFMessage

    live = fms_assist.LivePose()

    def yaw(q):
        return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))

    def on_wheel(msg):
        p = msg.pose.pose
        live.wheel = (p.position.x, p.position.y, yaw(p.orientation))

    def on_tf(msg):
        for t in msg.transforms:
            ids = t.header.frame_id.strip('/'), t.child_frame_id.strip('/')
            if ids == ('map', 'odom'):
                p, q = t.transform.translation, t.transform.rotation
                live.board_odom = compose(board, (p.x, p.y, yaw(q)))
                live.tf_t = node.now()  # AMCL post-dates the stamp by 1 s.

    def on_amcl(msg):
        c = msg.pose.covariance
        live.std_xy = math.sqrt(max(c[0], c[7], 0.0))
        live.std_yaw = math.sqrt(max(c[35], 0.0))

    wheel = '/odom_wheel' if os.environ.get('AMODE_FMS_EKF') == '1' else '/odom'
    node.create_subscription(Odometry, wheel, on_wheel, sd)
    node.create_subscription(TFMessage, '/tf', on_tf, sd)
    node.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', on_amcl, 5)
    on = [n for n in ('RPP', 'ENTRY', 'START_CHECK') if getattr(fms_assist, n)]
    node.get_logger().info(f'FMS assist | AMCL monitor on | {", ".join(on) or "-"}')
    return fms_assist.Assist(link, live, node.get_logger().info)


def navigator(node, link):
    """The navigation layer, and /amode/horizon (JSON, 2 Hz) for monitors."""
    import fms_horizon
    from std_msgs.msg import String

    nav = fms_horizon.Navigator(link, link.assist.live, node.get_logger().info)
    pub = node.create_publisher(String, '/amode/horizon', 1)

    def publish():
        if link.mission is None or link.run is None or not nav.events:
            return
        doc = {'mission': link.mission, 's_m': round(nav.s, 3), **nav.status()}
        doc['ahead'] = fms_horizon.ahead(nav.events, nav.s)
        pub.publish(String(data=json.dumps(doc)))

    node.create_timer(0.5, publish)
    vmax = fms_horizon.VMAX
    node.get_logger().info(f'FMS nav on | straight speed up to {vmax:.3f} m/s')
    return nav


def traffic(node, link):
    """Other robots from Main Control (/amode/traffic) for the following distance."""
    import fms_traffic
    from rclpy.qos import qos_profile_sensor_data as sd
    from std_msgs.msg import String

    t = fms_traffic.Traffic(link, node.get_logger().info)
    node.create_subscription(
        String, '/amode/traffic', lambda m: t.on_message(m.data, node.now()), sd
    )
    state = 'on' if t.on else 'off'
    node.get_logger().info(f'FMS traffic {state} | stop gap {fms_traffic.STOP_M} m')
    return t
