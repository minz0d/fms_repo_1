"""Build what main() serves from the settings.

| AMO_DB_DSN | AMO_SIMULATION | Result                                             |
|------------|----------------|----------------------------------------------------|
| unset      | unset          | health check only                                  |
| unset      | 1              | mock FMS in memory, admin@amo.local if a dev pass- |
|            |                | word is given, random JWT key per run              |
| set        | unset          | sign-in and snapshot from the database, no vehicles|
| set        | 1              | mock FMS writing to that database (throw-away only)|

AMO_ROS_DOMAINS (for example 30,31,32,33) replaces the mock vehicles with the
ROS 2 link (Stage 6): /amo/register is served in each domain and the vehicles in
AMO_VEHICLE_NOS may register. It cannot be combined with AMO_SIMULATION.

Operator commands need vehicles, so they answer 503 until a link exists.
"""

from __future__ import annotations

import logging
import secrets
import threading
from collections.abc import Callable
from contextlib import ExitStack
from dataclasses import dataclass, field
from datetime import UTC, datetime

from amo_main_control.adapters.db.accounts import PgAccounts
from amo_main_control.adapters.db.snapshot import PgOperations
from amo_main_control.adapters.db.store import PgStore
from amo_main_control.adapters.http.staff_routes import StaffApi
from amo_main_control.adapters.mock.accounts import MemoryAccounts
from amo_main_control.adapters.mock.mock_vehicle import MockVehicleLink
from amo_main_control.adapters.mock.signals import MockSignalController
from amo_main_control.adapters.mock.simulator import (
    GRAPH,
    HEADS,
    SIM_PLACES,
    SimSettings,
    Simulator,
)
from amo_main_control.adapters.mock.trips import LaneRoutes
from amo_main_control.adapters.ros.signal_boards import SignalBoards
from amo_main_control.adapters.ros.signal_feed import SignalFeed
from amo_main_control.adapters.ros.traffic_feed import TrafficFeed
from amo_main_control.application.auth import AuthService
from amo_main_control.application.context import FmsSettings
from amo_main_control.application.fms import Fms
from amo_main_control.application.snapshot import MemoryOperations
from amo_main_control.application.store import Store
from amo_main_control.config import Settings

_log = logging.getLogger(__name__)
DEV_ADMIN_EMAIL = 'admin@amo.local'


class ConfigError(RuntimeError):
    pass


@dataclass(frozen=True, slots=True)
class Runtime:
    staff: StaffApi | None = None
    simulator: Simulator | None = None
    # Background loops main() runs until shutdown; each takes the stop event.
    workers: tuple[Callable[[threading.Event], None], ...] = field(default=())


class Ticker:
    """Calls Fms.tick() about once a second (lost links, unanswered commands)."""

    def __init__(self, fms: Fms, period_s: float = 1.0) -> None:
        self.fms, self.period_s = fms, period_s

    def run(self, stop: threading.Event) -> None:
        while not stop.wait(self.period_s):
            try:
                self.fms.tick()
            except Exception:
                _log.exception('FMS tick failed')


def build(settings: Settings, stack: ExitStack) -> Runtime:
    ros = bool(settings.ros_domains)
    if ros and settings.simulation:
        raise ConfigError('AMO_ROS_DOMAINS and AMO_SIMULATION cannot be used together')
    if not settings.db_dsn and not settings.simulation and not ros:
        return Runtime()
    secret = settings.jwt_secret
    if not secret:
        if settings.db_dsn:
            raise ConfigError('AMO_JWT_SECRET is required with AMO_DB_DSN')
        secret = secrets.token_urlsafe(48)
        _log.warning('No AMO_JWT_SECRET: sign-ins end when this process stops')
    if settings.db_dsn:
        accounts = stack.enter_context(PgAccounts(settings.db_dsn))
        operations = stack.enter_context(PgOperations(settings.db_dsn))
    else:
        accounts, operations = _memory_accounts(settings), None
    auth = AuthService(accounts, secret, settings.session_ttl_s)
    if ros:
        fms, feed, traffic = _ros(settings, stack)
        workers = [Ticker(fms).run, traffic.run]
        signals = None
        if feed is not None:
            workers.append(feed.run)
            signals = feed.controller.snapshot
        if operations is None:
            operations = MemoryOperations(fms.store, signals=signals)
        return Runtime(
            StaffApi(auth, operations, fms.operator, fms.rides, fms.perception),
            workers=tuple(workers),
        )
    if not settings.simulation:
        return Runtime(StaffApi(auth, operations))
    fms, simulator = _simulation(settings, stack)
    if operations is None:
        operations = MemoryOperations(fms.store, signals=simulator.signals.snapshot)
    staff = StaffApi(auth, operations, fms.operator, fms.rides, fms.perception)
    return Runtime(staff, simulator)


def avoided_lanes(settings: Settings) -> frozenset[str]:
    """Lanes routes keep off: the road groups in AMO_AVOID_ROADS (e.g. junction,link)
    and the single lanes in AMO_AVOID_LANES (e.g. x_n_e,x_w_n)."""
    roads = {lane.road for lane in GRAPH.lanes.values()}
    unknown = sorted(set(settings.avoid_roads) - roads)
    if unknown:
        raise ConfigError(
            f'AMO_AVOID_ROADS: unknown road groups {unknown}; the map has {sorted(roads)}'
        )
    unknown = sorted(set(settings.avoid_lanes) - set(GRAPH.lanes))
    if unknown:
        raise ConfigError(f'AMO_AVOID_LANES: unknown lanes {unknown}')
    lanes = frozenset(
        key for key, lane in GRAPH.lanes.items() if lane.road in settings.avoid_roads
    ) | frozenset(settings.avoid_lanes)
    if lanes:
        _log.info(
            'Routes avoid %s (%d lanes)',
            ','.join((*settings.avoid_roads, *settings.avoid_lanes)),
            len(lanes),
        )
    return lanes


def _memory_accounts(settings: Settings) -> MemoryAccounts:
    accounts = MemoryAccounts()
    if settings.dev_password:
        accounts.add(DEV_ADMIN_EMAIL, 'Dev Admin', 'ADMIN', settings.dev_password)
        _log.info('Dev account %s added (memory only)', DEV_ADMIN_EMAIL)
    else:
        _log.warning('No AMO_DEV_PASSWORD: nobody can sign in to the simulation')
    return accounts


def _simulation(settings: Settings, stack: ExitStack) -> tuple[Fms, Simulator]:
    store: Store = Store()
    if settings.db_dsn:
        _log.warning('Simulation writes mock vehicles to the database in AMO_DB_DSN')
        store = PgStore(settings.db_dsn)
        stack.callback(store.close)
    link = MockVehicleLink(SIM_PLACES)
    sim_settings = SimSettings(ride_every_s=settings.sim_ride_every_s)
    routes = LaneRoutes(GRAPH, sim_settings.speed_mps, avoided_lanes(settings))
    fms = Fms(
        link,
        routes,
        lambda: datetime.now(UTC),
        FmsSettings(
            use_stands=settings.use_stands, junction_rule=settings.junction_rule
        ),
        store=store,
    )
    link.attach(fms.reports, fms.links)
    simulator = Simulator(fms, link, sim_settings)
    simulator.start()
    return fms, simulator


def _ros(
    settings: Settings, stack: ExitStack
) -> tuple[Fms, SignalFeed | None, TrafficFeed]:
    """Main Control with the ROS 2 vehicle link; needs ROS 2 and amo_msgs."""
    try:
        from amo_main_control.adapters.ros.rclpy_bus import RclpyBus
        from amo_main_control.adapters.ros.vehicle_link import RosVehicleLink
    except ImportError as error:  # pragma: no cover - depends on the machine
        raise ConfigError(f'AMO_ROS_DOMAINS needs ROS 2 Jazzy: {error}') from error
    store: Store = Store()
    if settings.db_dsn:
        store = PgStore(settings.db_dsn)
        stack.callback(store.close)
    buses = []
    for domain in settings.ros_domains:
        try:
            bus = RclpyBus(domain, 'amo_main_control')
        except ImportError as error:  # pragma: no cover - depends on the machine
            raise ConfigError(
                f'AMO_ROS_DOMAINS needs rclpy and amo_msgs (source the ROS 2 and '
                f'interfaces setup first): {error}'
            ) from error
        buses.append(bus)
    link = RosVehicleLink(buses)
    stack.callback(link.close)
    routes = LaneRoutes(GRAPH, SimSettings().speed_mps, avoided_lanes(settings))
    fms = Fms(
        link,
        routes,
        lambda: datetime.now(UTC),
        FmsSettings(
            depot_place_key=settings.home_place_key,
            use_stands=settings.use_stands,
            junction_rule=settings.junction_rule,
        ),
        store=store,
    )
    link.attach(fms.reports, fms.links)
    for vehicle_no in settings.vehicle_nos:
        if fms.store.vehicle_by_no(vehicle_no) is None:
            fms.add_vehicle(vehicle_no)
    link.start()
    _log.info(
        'ROS 2 vehicle link on domains %s for %s',
        ','.join(map(str, settings.ros_domains)),
        ','.join(settings.vehicle_nos),
    )
    feed = None
    if settings.signal_master:
        controller = MockSignalController(HEADS)
        boards = None
        if settings.signal_boards_domain is not None:
            board_bus = RclpyBus(settings.signal_boards_domain, 'amo_signal_boards')
            stack.callback(board_bus.close)
            boards = SignalBoards(board_bus, controller)
            _log.info(
                'Signal boards: ESP32 lights follow the plan in domain %d',
                settings.signal_boards_domain,
            )
        feed = SignalFeed(buses, controller, lambda: datetime.now(UTC), boards=boards)
        _log.info('Signal master on: phases to /amode/signals_fms in every domain')
    _log.info('Traffic feed on: other vehicles to /amode/traffic in every domain')
    return fms, feed, TrafficFeed(link, buses)
