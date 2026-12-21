"""Simulation mode: four mock Pinkies that drive, board and charge on their own.

Only for running the FMS screen without robots (AMO_SIMULATION=1). Nothing here
moves a real vehicle; results from it are simulated, never physical.
Each `step(dt)` moves the cars along the F-17 lane graph (amode-map) at
`speed_mps` or the zone limit, holds them at a stop line while their signal is
not green, plays the passenger (boarding / alighting confirmed after
`board_s`), charges at the depot, sends status, creates a ride every
`ride_every_s` and runs `Fms.tick()`.
"""

from __future__ import annotations

import logging
import math
import random
import threading
import uuid
from dataclasses import dataclass

from amo_main_control.adapters.mock.car import MockCar
from amo_main_control.adapters.mock.mock_vehicle import MockVehicleLink
from amo_main_control.adapters.mock.signals import MockSignalController
from amo_main_control.adapters.mock.trips import (
    Trip,
    load_graph,
    place_points,
    plan_trip,
    where,
)
from amo_main_control.application.fms import Fms
from amo_main_control.application.ride_service import RideError
from amo_main_control.domain.enums import CheckKind, CheckResult, TargetKind
from amo_main_control.domain.enums import VehicleState as S

_log = logging.getLogger(__name__)

GRAPH = load_graph()  # The shared map (G-3): twelve kerbside stops, depot bays D1-D4.
SIM_PLACES = place_points(GRAPH)
HEADS = {k: (v['green_phase'], v['yellow_phase']) for k, v in GRAPH.signals.items()}
STOP_GAP_M = 0.03  # A car waiting at a red light stops this far before the line.
YELLOW_GO_M = 0.05  # Closer than this to the line on yellow: keep going.
FOLLOW_GAP_M = 0.20  # Centre to centre: a car stops this far behind another.
FOLLOW_LOOK_M = 0.50  # How far ahead along its route a car looks for others.
ON_PATH_M = 0.07  # Another car this close to the route is in the way.
FOLLOW_GIVE_UP_S = 15.0  # Blocked longer than this: ignore the car ahead once.
STOPS = tuple(
    sorted((k for k in SIM_PLACES if k.startswith('S')), key=lambda k: int(k[1:]))
)
BAYS = tuple(sorted(k for k in SIM_PLACES if k[0] == 'D' and k[1:].isdigit())) or (
    'DEPOT',
)
SIM_VEHICLES = ('PINKY-01', 'PINKY-02', 'PINKY-03', 'PINKY-04')
_FULL_V, _EMPTY_V = 7.6, 6.8  # Pinky battery curve: 100 % and 0 %.
_READY_V = _EMPTY_V + 0.7 * (_FULL_V - _EMPTY_V)  # 70 % charging guard.


@dataclass(frozen=True, slots=True)
class SimSettings:
    speed_mps: float = 0.1
    ride_every_s: float = 30.0  # 0 turns automatic rides off.
    board_s: float = 5.0
    drain_v_per_s: float = 0.0005
    charge_v_per_s: float = 0.005
    user_id: int = 1  # Must exist in `users` when a database is used.
    seed: int = 7


class Simulator:
    def __init__(
        self, fms: Fms, link: MockVehicleLink, settings: SimSettings | None = None
    ) -> None:
        self.fms, self.link = fms, link
        self.settings = settings or SimSettings()
        self._rng = random.Random(self.settings.seed)
        self._run = uuid.uuid4().hex[:6]  # Keeps ride keys unique across runs.
        self._rides = 0
        self._next_ride = self.settings.ride_every_s
        self._clock = 0.0
        self._since: dict[int, tuple[S, float]] = {}  # Car id -> (state, since).
        self._blocked: dict[
            int, float
        ] = {}  # Car id -> seconds stopped behind another.
        self._dt = 1.0
        # Car id -> ((command, route), trip): planned again when either changes.
        self._trips: dict[int, tuple[tuple[object, object], Trip]] = {}
        self._bays: dict[int, str] = {}  # Car id -> its depot bay.
        self.signals = MockSignalController(HEADS)

    def start(self, vehicle_nos: tuple[str, ...] = SIM_VEHICLES) -> None:
        for bay, vehicle_no in enumerate(vehicle_nos):
            if self.fms.store.vehicle_by_no(vehicle_no) is None:
                self.fms.add_vehicle(vehicle_no)
            key = BAYS[bay % len(BAYS)]  # Each car has its own depot bay.
            car = self.link.connect(vehicle_no, key)
            self._bays[car.vehicle_id] = key

    def step(self, dt: float) -> None:
        self._clock += dt
        self._dt = dt
        self.signals.step(dt, self.fms.ctx.now())
        self.link.pump()
        for car in list(self.link.cars.values()):
            self._drive(car, dt)
            self._wait(car, dt)
        self.link.pump()
        self.link.publish_status()
        self._maybe_ride()
        self.fms.tick()

    def run(self, stop: threading.Event, period_s: float = 1.0) -> None:
        """Step until `stop` is set; one failed step is logged, not fatal."""
        while not stop.wait(period_s):
            try:
                self.step(period_s)
            except Exception:
                _log.exception('Simulation step failed')

    def _drive(self, car: MockCar, dt: float) -> None:
        car.speed_mps = 0.0
        if car.drive is None or car.halted:
            return
        trip = self._trip(car)
        if trip is None:
            return
        lane = where(trip)[3]
        limit = GRAPH.speed_limit(lane) if lane else None
        travel = min(self.settings.speed_mps, limit or math.inf) * dt
        travel = min(travel, self._signal_room(trip), self._car_room(car, trip))
        car.battery_v = max(_EMPTY_V, car.battery_v - self.settings.drain_v_per_s * dt)
        trip.travelled = min(trip.length, trip.travelled + travel)
        car.x_m, car.y_m, yaw, _ = where(trip)
        if travel > 0:
            car.yaw_rad, car.speed_mps = yaw, travel / dt
        if trip.travelled < trip.length:
            return
        del self._trips[car.vehicle_id]
        home = car.drive.target_kind == TargetKind.DEPOT
        at_depot = car.drive.target_place_key == self.fms.ctx.settings.depot_place_key
        self.link.arrive(car.vehicle_id)
        if home:
            self.link.dock(car.vehicle_id)
            bay = self._bays.get(car.vehicle_id)
            if bay and at_depot:  # From the aisle end into its bay (turn on the spot).
                car.x_m, car.y_m = SIM_PLACES[bay]
            # At a waiting stand the car stays where it stopped, on the lane.

    def _trip(self, car: MockCar) -> Trip | None:
        """The trip for the car's current drive command, planned when it changes."""
        key = (car.drive, car.route)
        planned, trip = self._trips.get(car.vehicle_id, (None, None))
        if planned == key and trip is not None:
            return trip
        pose = (car.x_m, car.y_m, car.yaw_rad)
        try:
            trip = plan_trip(
                GRAPH, pose, car.drive.target_place_key, via=list(car.route)
            )
        except (LookupError, ValueError) as error:
            _log.warning('No simulated route for %s: %s', car.vehicle_no, error)
            return None
        self._trips[car.vehicle_id] = (key, trip)
        return trip

    def _car_room(self, car: MockCar, trip: Trip) -> float:
        """How far the car may go before it is FOLLOW_GAP_M behind another car.

        What the real Pinky's LiDAR guard and following distance do; without it
        mock cars drove through each other. Looks along the car's own route, so
        a car on the opposite lane or around a corner is not in the way.
        """
        others = [
            (o.x_m, o.y_m)
            for o in self.link.cars.values()
            if o is not car and math.isfinite(o.x_m)
        ]
        waited = self._blocked.get(car.vehicle_id, 0.0)
        if not others or waited > FOLLOW_GIVE_UP_S:
            self._blocked[car.vehicle_id] = 0.0
            return math.inf  # Two cars on each other's way (the yard): creep on.
        start = trip.travelled
        probe = Trip(trip.target, trip.points, trip.cum, trip.lanes)
        step = 0.02
        ahead = step
        while ahead <= FOLLOW_LOOK_M and start + ahead <= trip.length:
            probe.travelled = start + ahead
            x, y, _, _ = where(probe)
            if any(math.dist((x, y), o) < ON_PATH_M for o in others):
                room = max(0.0, ahead - FOLLOW_GAP_M)
                if room == 0.0:
                    self._blocked[car.vehicle_id] = waited + self._dt
                return room
            ahead += step
        self._blocked[car.vehicle_id] = 0.0
        return math.inf

    def _signal_room(self, trip: Trip) -> float:
        """How far the car may go before the next stop line it must wait at."""
        for at, head in trip.stops:
            gap = at - trip.travelled
            if gap <= 0:
                continue
            light = self.signals.head_state(head)
            if light == 'GREEN' or (light == 'YELLOW' and gap < YELLOW_GO_M):
                return math.inf
            return max(0.0, gap - STOP_GAP_M)
        return math.inf

    def _wait(self, car: MockCar, dt: float) -> None:
        state, since = self._since.get(car.vehicle_id, (None, self._clock))
        if state is not car.state:
            self._since[car.vehicle_id] = (car.state, self._clock)
            since = self._clock
        waited = self._clock - since
        if car.state is S.CHARGING:
            charged = car.battery_v + self.settings.charge_v_per_s * dt
            car.battery_v = min(_FULL_V, charged)
            if car.battery_v >= _READY_V and waited >= self.settings.board_s:
                self.link.finish_charging(car.vehicle_id)
        elif car.state is S.WAIT_BOARDING and waited >= self.settings.board_s:
            self._passenger(car, CheckKind.BOARDING)
        elif car.state is S.STOPPED_WAIT and waited >= self.settings.board_s:
            self._passenger(car, CheckKind.ALIGHTING)

    def _passenger(self, car: MockCar, kind: CheckKind) -> None:
        dispatch = self.fms.store.open_dispatch_of_vehicle(car.vehicle_id)
        if dispatch is None:
            return
        try:
            self.fms.perception.on_passenger_check(
                dispatch.request_id,
                car.vehicle_id,
                kind,
                CheckResult.CONFIRMED,
                f'sim-{dispatch.id}-{kind}',
            )
        except RideError as error:  # E.g. the ride was taken away meanwhile.
            _log.debug('Simulated %s refused: %s', kind, error)

    def _maybe_ride(self) -> None:
        every = self.settings.ride_every_s
        if every <= 0 or self._clock < self._next_ride:
            return
        self._next_ride += every
        self._rides += 1
        pickup, destination = self._rng.sample(STOPS, 2)
        key = f'sim-{self._run}-{self._rides}'
        try:
            self.fms.rides.request_ride(self.settings.user_id, key, pickup, destination)
        except RideError as error:
            _log.warning('Simulated ride refused: %s', error)
