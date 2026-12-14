"""Run the basic driving scenarios in the simulator and check them (simulated).

python -m amode_drive.sim.run            # all five, summary table
python -m amode_drive.sim.run F5 --plot /tmp/f5.png
"""

from __future__ import annotations

import argparse
import math
import sys
from dataclasses import dataclass, field

from amode_map.export import to_dict

from amode_drive.brain import Brain, BrainConfig
from amode_drive.drivers import keeper_for
from amode_drive.mission import Mission
from amode_drive.scenarios import SCENARIOS, Scenario
from amode_drive.signals import RED
from amode_drive.sim.world import World
from amode_drive.testroads import prepare

HALF_LENGTH = 0.073


@dataclass
class Result:
    key: str
    arrived: bool = False
    seconds: float = 0.0
    lateral_max: float = 0.0
    lateral_rms: float = 0.0
    lateral_at: str = ''
    map_lateral_max: float = 0.0  # Junctions, links and lane changes.
    school_max: float = 0.0
    red_runs: int = 0
    stops: list[float] = field(default_factory=list)  # Bumper to line, metres.
    turns: list[str] = field(default_factory=list)
    changes: int = 0
    overtakes: int = 0
    defers: int = 0
    nearest_m: float = 9.0  # Closest centre distance to another car.
    collisions: int = 0
    vision_share: float = 0.0
    end_lane: str = ''
    problems: list[str] = field(default_factory=list)


def _monitor(world: World, ego, res: Result, acc: dict, own: bool = False) -> None:
    """own: the robot picks its own lane (vision changes), so the error is to
    the nearest lane, not to the planned path, and not while changing."""
    m = ego.brain.mission
    s, off = m.plan.path.project(ego.pose[:2], m.d - 0.2, m.d + 0.3)
    lane = m.plan.lane_at(s)
    changing = False
    if own:
        lane, _, off = world.dmap.graph.locate(ego.pose[:2], heading=ego.pose[2])
        changing = ego.last is not None and ego.last.info.get('src') == 'shift'
        settling = ego.brain.travelled - ego.brain.changed_at < 0.15
        if settling:  # Just across: held to the looser change limit, as in map mode.
            res.map_lateral_max = max(res.map_lateral_max, abs(off))
    if changing or (own and settling):
        pass
    elif own or (not m.plan.map_only(s) and not m.plan.change_at(s)):
        if abs(off) > res.lateral_max:
            res.lateral_max, res.lateral_at = abs(off), f'{lane}@{world.t:.0f}s'
        acc['sq'] += off * off
        acc['n'] += 1
    else:
        res.map_lateral_max = max(res.map_lateral_max, abs(off))
    if world.dmap.graph.lanes[lane].zone == 'school_30':
        res.school_max = max(res.school_max, ego.v)
    cmd = ego.last
    if cmd is not None:
        acc['vision'] += cmd.source == 'vision'
        acc['cmds'] += 1
    if acc.get('plan') is not m.plan:
        acc['plan'], acc['front'] = m.plan, s + HALF_LENGTH
    front = s + HALF_LENGTH
    heads = world.heads()
    for g in m.plan.gates:
        if acc['front'] < g.at <= front and heads.get(g.signal) == RED:
            res.red_runs += 1
    acc['front'] = front
    if ego.v < 0.002 and ego.last and ego.last.state == 'line':
        nxt = [g.at - front for g in m.plan.gates if g.at > front - 0.01]
        if nxt and (not res.stops or abs(res.stops[-1] - nxt[0]) > 1e-3):
            if not acc.get('stopped'):
                res.stops.append(round(nxt[0], 3))
            acc['stopped'] = True
    else:
        acc['stopped'] = False


def run(sc: Scenario, seed: int = 1, plot: str | None = None) -> Result:
    dmap, stops, actor_stops = prepare(sc, to_dict())
    gate_mode = 'stop_and_go' if sc.signals == 'none' else 'signal'
    world = World(dmap, seed, 'sim' if sc.signals != 'none' else 'none')
    world.phase_offset = sc.phase_offset
    keep = sc.road.startswith('vision')  # Lane keeping without the map.
    own = keep and (bool(sc.changes) or any(sc.room))
    brain = (
        keeper_for(sc, gate_mode)
        if keep
        else Brain(dmap, BrainConfig(gate_mode=gate_mode))
    )
    if keep:  # Its mission only tells the simulator which lane the camera sees.
        brain.mission = Mission(dmap, stops, sc.key)
    ego = world.add_brain('ego', brain, stops)
    for a, a_stops in zip(sc.actors, actor_stops, strict=True):
        world.add_scripted(a.name, a_stops, a.speed)
    res = Result(sc.key)
    acc = {'sq': 0.0, 'n': 0, 'vision': 0, 'cmds': 0}
    g = ego.brain.mission.dmap.graph
    turns = [m.kind for m in ego.brain.mission.plan.route.maneuvers
             if g.lanes[m.lane].road == 'junction' and m.kind in ('left', 'right')]  # fmt: skip
    while world.t < sc.seconds:
        world.step()
        if keep:
            ego.brain.mission.track(ego.pose)  # Ground truth, for the checks.
        if round(world.t / 0.01) % 5 == 0:
            _monitor(world, ego, res, acc, own)
        done = ego.last and ego.last.state == 'arrived' if keep else None
        if (done or ego.brain.mission.done) and ego.v < 0.002:
            res.arrived = True
            break
    res.seconds = round(world.t, 1)
    res.lateral_rms = math.sqrt(acc['sq'] / max(acc['n'], 1))
    res.vision_share = acc['vision'] / max(acc['cmds'], 1)
    res.turns = turns
    ev = [e for _, e in ego.brain.events]
    if not keep:  # Vision runs count only the changes they made themselves.
        res.changes = sum(m.kind.startswith('change') for m in
                          ego.brain.mission.plan.route.maneuvers)  # fmt: skip
    res.end_lane = world.dmap.graph.locate(ego.pose[:2], heading=ego.pose[2])[0]
    res.changes += sum(e in ('change', 'overtake') for e in ev)
    res.overtakes = ev.count('overtake')
    res.defers = ego.brain.changer.defers if not keep else 0
    for other in world.cars[1:]:
        near = min(
            math.dist(a[1:3], b[1:3])
            for a, b in zip(ego.trace, other.trace, strict=False)
        )
        res.nearest_m = round(min(res.nearest_m, near), 3)
    res.collisions = len(world.collisions)
    _check(sc, res)
    if plot:
        from amode_drive.sim.plot import draw

        draw(world, sc, plot)
    return res


def _check(sc: Scenario, r: Result) -> None:
    exp = sc.expect
    if not r.arrived:
        r.problems.append('did not arrive')
    if r.collisions:
        r.problems.append(f'{r.collisions} collisions')
    if r.lateral_max > 0.04:  # Body edge (60 mm) still on its own lane line.
        r.problems.append(f'lateral error {r.lateral_max:.3f} m at {r.lateral_at}')
    if r.map_lateral_max > 0.05:
        r.problems.append(f'map-guided lateral error {r.map_lateral_max:.3f} m')
    if r.red_runs:
        r.problems.append(f'{r.red_runs} red light runs')
    if any(not -0.005 <= x <= 0.06 for x in r.stops):
        r.problems.append(f'stop positions {r.stops}')
    if 'school_max' in exp and r.school_max > exp['school_max']:
        r.problems.append(f'school zone speed {r.school_max:.3f}')
    if 'turns' in exp and tuple(r.turns) != exp['turns']:
        r.problems.append(f'turns {r.turns}')
    if 'changes' in exp and r.changes < exp['changes']:
        r.problems.append(f'{r.changes} lane changes')
    if 'end_lane' in exp and not r.end_lane.startswith(exp['end_lane']):
        r.problems.append(f'ended in lane {r.end_lane}')
    if 'overtakes' in exp and r.overtakes < exp['overtakes']:
        r.problems.append(f'{r.overtakes} overtakes')
    if r.nearest_m < 0.17:  # Car length 0.146 plus a little: a near miss.
        r.problems.append(f'came within {r.nearest_m} m of another car')


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('keys', nargs='*', default=list(SCENARIOS))
    ap.add_argument('--seed', type=int, default=1)
    ap.add_argument('--plot', help='PNG path; with several scenarios, a prefix')
    args = ap.parse_args(argv)
    bad = 0
    for key in args.keys:
        plot = args.plot and (
            args.plot if len(args.keys) == 1 else f'{args.plot}{key}.png'
        )
        r = run(SCENARIOS[key], args.seed, plot)
        bad += bool(r.problems)
        print(f'{key} {"PASS" if not r.problems else "FAIL"} {r.seconds:6.1f}s '
              f'lat max {r.lateral_max * 1000:4.1f} rms {r.lateral_rms * 1000:4.1f} '
              f'map {r.map_lateral_max * 1000:4.1f} mm '
              f'vision {r.vision_share:4.0%} school {r.school_max:.3f} '
              f'stops {r.stops} turns {r.turns} changes {r.changes} '
              f'overtakes {r.overtakes} gap waits {r.defers} nearest {r.nearest_m} m '
              f'{"; ".join(r.problems)}')  # fmt: skip
    return 1 if bad else 0


if __name__ == '__main__':
    sys.exit(main())
