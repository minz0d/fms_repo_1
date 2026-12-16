"""Four Pinkys on the G-3 map under Main Control, in one simulation (simulated only).

What runs, and what is real code:
- Main Control: the real `Fms` (dispatch, routing, lookahead, links) behind the
  real `RosVehicleLink`, on in-process `MemoryBus`es (one per Pinky domain).
- Vehicles: the real `VehicleAgent` (basic_drive) per car, talking to the real
  driving `Brain` the way `brain_node` does: a `start` makes a new Brain on the
  mission's stops, `stop`/`resume` hold it, and the brain's status goes back as
  `drive_status` with `map_pose`.
- The world: `amode_drive.sim.World` - unicycle cars with command delay, noisy
  lane views, LiDAR hits from the other cars, drifting odometry, simulated
  signals, collision detection. Not real: cameras, Wi-Fi, localisation drift
  beyond the odometry model, passengers (they board after `board_s`).

Checks are the scenario simulator's (`sim/run.py`): red-light runs, stop-line
stop positions, lateral error, collisions and near misses, per car; plus fleet
figures: rides completed, waiting times, routes planned, detours, reservations.

Run from the repository root with the Main Control environment:

    PYTHONPATH=Equipment/AMOVehicle/AmoControlBoard/DrivingController/basic_drive \\
    Service/AMOMainServer/AmoMainControlService/.venv/bin/python \\
    tests/integration/fleet_sim.py --minutes 60 --ride-every 30 --out /tmp/fleet
"""

from __future__ import annotations

import argparse
import json
import logging
import math
import random
import sys
from collections import Counter
from dataclasses import dataclass, field
from datetime import UTC, datetime, timedelta
from pathlib import Path

from amo_main_control.adapters.mock.simulator import GRAPH
from amo_main_control.adapters.mock.trips import LaneRoutes
from amo_main_control.adapters.ros.bus import MemoryBus
from amo_main_control.adapters.ros.vehicle_link import RosVehicleLink
from amo_main_control.application.context import FmsSettings
from amo_main_control.application.fms import Fms
from amo_main_control.application.ride_service import RideError
from amo_main_control.domain.enums import (
    CheckKind,
    CheckResult,
    RequestStatus,
    VehicleState,
)
from amode_drive import commands as brain_commands
from amode_drive.brain import Brain, BrainConfig
from amode_drive.plan import DriveMap
from amode_drive.sim.run import Result, _monitor
from amode_drive.sim.world import BRAIN_DT, DT, World
from amode_drive.vehicle_agent import VehicleAgent
from amode_map.export import to_dict

_log = logging.getLogger('fleet_sim')

DOMAINS = (30, 31, 32, 33)
NOS = ('PINKY-01', 'PINKY-02', 'PINKY-03', 'PINKY-04')
START = ('S1', 'S4', 'S7', 'S10')  # Kerbside stops spread around the loop.
STOPS = tuple(f'S{i}' for i in range(1, 13))
T0 = datetime(2026, 12, 15, 9, 0, tzinfo=UTC)


class SimClock:
    """Simulated time for Main Control; `world.t` seconds after T0."""

    def __init__(self, world: World) -> None:
        self.world = world

    def __call__(self) -> datetime:
        return T0 + timedelta(seconds=self.world.t)


class AgentBus:
    """The vehicle-side view of a MemoryBus (the ROS node's bus interface)."""

    def __init__(self, bus: MemoryBus) -> None:
        self.bus, self.types = bus, bus.types

    def publisher(self, name, kind):
        return self.bus.publisher(name, kind, None)

    def subscribe(self, name, kind, callback) -> None:
        self.bus.subscribe(name, kind, None, callback)

    def call(self, name, request):
        return self.bus.call(name, request)


@dataclass
class CarStats:
    result: Result
    acc: dict = field(
        default_factory=lambda: {'sq': 0.0, 'n': 0, 'vision': 0, 'cmds': 0}
    )
    missions: int = 0
    stuck_s: float = 0.0  # Time with a drive but not moving and not at a line.
    jumps: list = field(default_factory=list)  # Belief teleport per start (m).
    stuck_states: Counter = field(default_factory=Counter)
    stuck_reported: bool = False
    belief_err_max: float = 0.0
    belief_err_first_bad: float | None = None  # t when belief error first > 0.15 m.


class SimCar:
    """One Pinky: world car + brain (per mission) + vehicle agent."""

    def __init__(self, fleet: Fleet, index: int) -> None:
        self.fleet, self.index = fleet, index
        self.no, self.domain, self.place = NOS[index], DOMAINS[index], START[index]
        dmap = fleet.dmap
        start = dmap.graph.access(self.place)
        # A first, empty mission puts the car at its stop; the brain is 'arrived'.
        self.brain = Brain(dmap, BrainConfig(gate_mode='signal'))
        self.car = fleet.world.add_brain(
            self.no, self.brain, [start, (start[0], start[1] + 0.001)]
        )
        self.agent = VehicleAgent(
            AgentBus(fleet.buses[self.domain]),
            self.no,
            dmap.graph,
            self.place,
            self.on_mission,
            state='IDLE',
            battery_fixed_pct=90.0,
            now=fleet.clock,
        )
        self.stats = CarStats(Result(self.no))
        self.last_status_t = -1.0
        self.last_report_t = -1.0

    # Agent -> brain (what brain_node._apply does) ---------------------------

    def on_mission(self, text: str) -> None:
        c = brain_commands.parse(text, frozenset(self.fleet.dmap.graph.lanes))
        if c.cmd == 'start':
            believed = (
                self.brain.loc.to_map(self.car.odom) if self.brain.loc.ready else None
            )
            # As brain_node does: a start while moving keeps the belief.
            moving = abs(self.car.v) > 0.005
            kept = (
                not self.fleet.args.always_reanchor
                and moving
                and self.brain.mission is not None
                and self.brain.retarget(list(c.stops), self.car.odom, c.name)
            )
            if not kept:  # What brain_node did before: a fresh brain, re-anchored.
                self.brain = Brain(self.fleet.dmap, BrainConfig(gate_mode='signal'))
                self.brain.start(list(c.stops), self.car.odom, c.name)
                self.car.brain = self.brain
            self.stats.missions += 1
            anchor = self.brain.mission.start_pose
            true = self.car.pose
            jump = math.dist(anchor[:2], true[:2])  # Belief teleport at this start.
            lane_true = self.fleet.dmap.graph.locate(true[:2], heading=true[2])[0]
            self.stats.jumps.append(round(jump, 3))
            self.fleet.log(
                'mission', self.no, c.name, stops=len(c.stops), first=c.stops[0][0],
                lane_true=lane_true, jump_m=round(jump, 3), kept=bool(kept),
                belief_err_m=round(math.dist(believed[:2], true[:2]), 3) if believed else None,
                v=round(self.car.v, 3),
            )  # fmt: skip
        elif c.cmd in ('stop', 'resume'):
            self.brain.hold(c.cmd == 'stop')
        elif c.cmd == 'cancel':
            self.brain = Brain(self.fleet.dmap, BrainConfig(gate_mode='signal'))
            self.car.brain = self.brain

    # Brain -> agent (what brain_node.tick publishes) -----------------------

    def report(self) -> None:
        out = self.car.last
        info = {
            'state': out.state if out else 'idle',
            'v': out.v if out else 0.0,
            'mission': getattr(self.brain.mission, 'name', None),
        }
        if self.brain.loc.ready:
            info['map_pose'] = list(self.brain.loc.to_map(self.car.odom))
        self.agent.on_drive_status(info)

    def monitor(self) -> None:
        m = self.brain.mission
        if m is None or m.done:
            return
        if self.brain.loc.ready:
            err = math.dist(self.brain.loc.to_map(self.car.odom)[:2], self.car.pose[:2])
            self.stats.belief_err_max = max(self.stats.belief_err_max, err)
            if err > 0.15 and self.stats.belief_err_first_bad is None:
                self.stats.belief_err_first_bad = round(self.fleet.world.t, 1)
                self.fleet.log('belief_lost', self.no, err_m=round(err, 3),
                               mission=m.name, lane=m.plan.lane_at(m.d))  # fmt: skip
        _monitor(self.fleet.world, self.car, self.stats.result, self.stats.acc)
        if self.agent.drive is not None and self.car.v < 0.002:
            state = self.car.last.state if self.car.last else ''
            if state not in ('line', 'arrived', 'idle', 'hold'):
                self.stats.stuck_s += BRAIN_DT
                self.stats.stuck_states[state] += BRAIN_DT
                if self.stats.stuck_s > 60 and not self.stats.stuck_reported:
                    self.stats.stuck_reported = True
                    others = sorted(
                        (round(math.dist(self.car.pose[:2], o.pose[:2]), 2), o.name)
                        for o in self.fleet.world.cars
                        if o is not self.car
                    )
                    self.fleet.log('stuck', self.no, state=state, lane=m.plan.lane_at(m.d),
                                   caps=self.car.last.info.get('caps') if self.car.last else None,
                                   nearest=others[:2], fms=str(self.fleet.fms.store.vehicles[self.agent.vehicle_id].state))  # fmt: skip


class Fleet:
    def __init__(self, args: argparse.Namespace) -> None:
        self.args = args
        self.doc = to_dict()
        self.dmap = DriveMap(self.doc)
        self.world = World(self.dmap, seed=args.seed, signals='sim')
        self.clock = SimClock(self.world)
        self.buses = {d: MemoryBus(d) for d in DOMAINS}
        self.link = RosVehicleLink(self.buses.values(), now=self.clock)
        self.fms = Fms(
            self.link,
            LaneRoutes(GRAPH, speed_mps=0.1),
            self.clock,
            FmsSettings(
                reroute_every_s=1e9 if args.no_reroute else 3.0,
                depot_place_key=args.home,
                use_stands=args.stands,
                junction_rule=args.traffic,
            ),
        )
        self.link.attach(self.fms.reports, self.fms.links)
        for no in NOS:
            self.fms.add_vehicle(no)
        self.link.start()
        self.cars = [SimCar(self, i) for i in range(args.vehicles)]
        self.rng = random.Random(args.seed)
        self.events: list[dict] = []
        self.ride_keys = 0
        self.next_ride = 5.0
        self.wait_since: dict[int, float] = {}  # Vehicle id -> state entered at.
        self.last_state: dict[int, VehicleState] = {}
        self.next_tick = 0.0
        self.next_pump = 0.0

    def log(self, kind: str, *who, **fields) -> None:
        self.events.append(
            {'t': round(self.world.t, 1), 'kind': kind, 'who': who, **fields}
        )

    # Passengers and rides ------------------------------------------------

    def _rides(self) -> None:
        every = self.args.ride_every
        if every <= 0 or self.world.t < self.next_ride:
            return
        self.next_ride += every
        self.ride_keys += 1
        pickup, destination = self.rng.sample(STOPS, 2)
        try:
            r = self.fms.rides.request_ride(
                1, f'fleet-{self.ride_keys}', pickup, destination
            )
            self.log('ride', r.id, pickup=pickup, destination=destination)
        except RideError as error:
            self.log('ride_refused', str(error))

    def _passengers(self) -> None:
        store = self.fms.store
        for v in list(store.vehicles.values()):
            if self.last_state.get(v.id) is not v.state:
                self.last_state[v.id], self.wait_since[v.id] = v.state, self.world.t
            waited = self.world.t - self.wait_since.get(v.id, self.world.t)
            if waited < self.args.board_s:
                continue
            kind = {
                VehicleState.WAIT_BOARDING: CheckKind.BOARDING,
                VehicleState.STOPPED_WAIT: CheckKind.ALIGHTING,
            }.get(v.state)
            if kind is None:
                continue
            dispatch = store.open_dispatch_of_vehicle(v.id)
            if dispatch is None:
                continue
            try:
                self.fms.perception.on_passenger_check(
                    dispatch.request_id, v.id, kind, CheckResult.CONFIRMED,
                    f'fleet-{dispatch.id}-{kind}',
                )  # fmt: skip
                self.wait_since[v.id] = self.world.t  # Do not confirm twice.
            except RideError as error:
                self.log('check_refused', v.vehicle_no, str(error))

    # Main loop -------------------------------------------------------------

    def run(self) -> None:
        end = self.args.minutes * 60.0
        for car in self.cars:
            car.agent.connect()
        self.pump()
        while self.world.t < end:
            self.world.step()
            t = self.world.t
            tick = round(t / DT)
            if tick % round(BRAIN_DT / DT) == 0:
                for car in self.cars:
                    car.monitor()
            if tick % 10 == 0:  # 10 Hz: drive status to the agents, bus traffic.
                for car in self.cars:
                    car.report()
                self.pump()
            if tick % 50 == 0:  # 2 Hz: vehicle status to Main Control.
                for car in self.cars:
                    car.agent.publish_status()
                self.pump()
            if tick % 100 == 0:  # 1 Hz: Main Control tick, agents, passengers, rides.
                for car in self.cars:
                    car.agent.step()
                self.fms.tick()
                self._passengers()
                self._rides()
                self.pump()
            if tick % 6000 == 0 and t > 0:
                _log.info('%s min: %s', round(t / 60), self.headline())

    def pump(self) -> None:
        for _ in range(5):
            if not any(bus.pump() for bus in self.buses.values()):
                break

    # Report ----------------------------------------------------------------

    def headline(self) -> str:
        store = self.fms.store
        done = sum(r.status is RequestStatus.COMPLETED for r in store.requests.values())
        return (
            f'rides {len(store.requests)} completed {done}, '
            f'collisions {len(self.world.collisions)}, '
            f'red runs {sum(c.stats.result.red_runs for c in self.cars)}'
        )

    def report(self) -> dict:
        store = self.fms.store
        requests = list(store.requests.values())
        by_status = Counter(str(r.status) for r in requests)
        waits = []
        for r in requests:
            boarded = next(
                (e for e in store.events if e.type == 'STATE_CHANGED'
                 and e.state_to is VehicleState.WAIT_BOARDING and e.dispatch_id
                 and store.dispatches.get(e.dispatch_id) and store.dispatches[e.dispatch_id].request_id == r.id),
                None,
            )  # fmt: skip
            if boarded is not None:
                waits.append((boarded.received_at - r.received_at).total_seconds())
        fms_events = Counter(
            e.type for e in store.events if e.producer == 'MAIN_CONTROL'
        )
        codes = Counter(
            str(e.result_code) for e in store.events if e.producer == 'VEHICLE'
        )
        refused = Counter(
            f'{e.type}:{e.result_code}'
            for e in store.events
            if e.producer == 'VEHICLE' and str(e.result_code) != 'APPLIED'
        )
        cars = {}
        for c in self.cars:
            res = c.stats.result
            res.lateral_rms = math.sqrt(c.stats.acc['sq'] / max(c.stats.acc['n'], 1))
            cars[c.no] = {
                'missions': c.stats.missions,
                'lateral_max_m': round(res.lateral_max, 3),
                'lateral_at': res.lateral_at,
                'lateral_rms_m': round(res.lateral_rms, 4),
                'map_lateral_max_m': round(res.map_lateral_max, 3),
                'red_runs': res.red_runs,
                'stops_mm': [round(s * 1000) for s in res.stops],
                'stuck_s': round(c.stats.stuck_s, 1),
                'stuck_states': {
                    k: round(v) for k, v in c.stats.stuck_states.most_common(4)
                },
                'belief_err_max_m': round(c.stats.belief_err_max, 3),
                'belief_lost_at_s': c.stats.belief_err_first_bad,
                'start_jumps_m': {
                    'n': len(c.stats.jumps),
                    'max': max(c.stats.jumps, default=0.0),
                    'over_5cm': sum(j > 0.05 for j in c.stats.jumps),
                },
                'fms_state': str(store.vehicles[c.agent.vehicle_id].state),
                'brain_events': Counter(e for _, e in c.brain.events).most_common(5),
            }
        near = 9.0
        for i, a in enumerate(self.world.cars):
            for b in self.world.cars[i + 1 :]:
                near = min(
                    near,
                    min(
                        math.dist(p[1:3], q[1:3])
                        for p, q in zip(a.trace, b.trace, strict=False)
                    ),
                )
        return {
            'minutes': self.args.minutes,
            'vehicles': len(self.cars),
            'rides': dict(by_status),
            'wait_to_boarding_s': {
                'n': len(waits),
                'mean': round(sum(waits) / len(waits), 1) if waits else None,
                'max': round(max(waits), 1) if waits else None,
            },
            'fms_events': dict(fms_events),
            'report_codes': dict(codes),
            'refused_reports': dict(refused),
            'collisions': [(round(t, 1), a, b) for t, a, b in self.world.collisions],
            'nearest_m': round(near, 3),
            'cars': cars,
        }


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--minutes', type=float, default=60.0)
    ap.add_argument('--ride-every', type=float, default=30.0, help='seconds; 0 = none')
    ap.add_argument('--board-s', type=float, default=5.0)
    ap.add_argument('--vehicles', type=int, default=4)
    ap.add_argument('--seed', type=int, default=7)
    ap.add_argument(
        '--out', default='/tmp/fleet', help='prefix for report and event log'
    )
    ap.add_argument(
        '--no-reroute', action='store_true', help='Main Control never sends APPLY_ROUTE'
    )
    ap.add_argument(
        '--home', default='DEPOT', help='where idle vehicles go (AMO_HOME_PLACE)'
    )
    ap.add_argument(
        '--stands',
        action='store_true',
        help='idle vehicles wait at the stands W1-W4 (AMO_STANDS=1)',
    )
    ap.add_argument(
        '--traffic',
        default='occupancy',
        choices=('occupancy', 'reservation'),
        help='junction and merge rule (AMO_TRAFFIC)',
    )
    ap.add_argument(
        '--keep-localizer',
        action='store_true',
        help='accepted for older commands; this is the default now',
    )
    ap.add_argument(
        '--always-reanchor',
        action='store_true',
        help='re-anchor the brain on every start, also while driving (how '
        'brain_node behaved before retarget; not what the robots run)',
    )
    ap.add_argument('-v', '--verbose', action='store_true')
    args = ap.parse_args(argv)
    logging.basicConfig(
        level=logging.DEBUG if args.verbose else logging.INFO,
        format='%(asctime)s %(name)s %(message)s',
    )
    fleet = Fleet(args)
    try:
        fleet.run()
    finally:
        report = fleet.report()
        Path(f'{args.out}-report.json').write_text(
            json.dumps(report, indent=1, default=str)
        )
        Path(f'{args.out}-events.json').write_text(
            json.dumps(fleet.events, indent=0, default=str)
        )
        store = fleet.fms.store
        Path(f'{args.out}-fms-events.jsonl').write_text(
            '\n'.join(
                json.dumps(
                    {
                        't': e.received_at.isoformat(),
                        'type': e.type,
                        'vehicle': e.vehicle_id,
                        'request': e.request_id,
                        'dispatch': e.dispatch_id,
                        'command': e.command_id,
                        'code': str(e.result_code) if e.result_code else None,
                        'details': e.details,
                    },
                    default=str,
                )
                for e in store.events
            )
        )
        print(json.dumps(report, indent=1, default=str))
    return 0


if __name__ == '__main__':
    sys.exit(main())
