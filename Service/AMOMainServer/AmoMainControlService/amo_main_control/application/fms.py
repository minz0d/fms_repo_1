"""Wire the FMS services together around one context."""

from __future__ import annotations

from collections.abc import Callable
from datetime import datetime

from amo_main_control.application.context import FmsContext, FmsSettings
from amo_main_control.application.dispatch_service import DispatchService
from amo_main_control.application.intersections import IntersectionService
from amo_main_control.application.link_service import VehicleLinkService
from amo_main_control.application.operator_service import OperatorService
from amo_main_control.application.perception_service import PerceptionService
from amo_main_control.application.ports import RouteEstimator, VehicleCommandPort
from amo_main_control.application.records import Vehicle
from amo_main_control.application.report_service import VehicleReportService
from amo_main_control.application.ride_service import RideService
from amo_main_control.application.routing import RouteService
from amo_main_control.application.stands import StandService
from amo_main_control.application.store import Store
from amo_main_control.application.stuck_watch import StuckWatch


class Fms:
    def __init__(
        self,
        link: VehicleCommandPort,
        routes: RouteEstimator,
        now: Callable[[], datetime],
        settings: FmsSettings | None = None,
        store: Store | None = None,
    ) -> None:
        self.ctx = FmsContext(store or Store(), link, routes, now, settings)
        self.stands = StandService(self.ctx)
        self.ctx.home_for = self.stands.home_for
        self.dispatch = DispatchService(self.ctx)
        self.routing = RouteService(self.ctx)
        self.intersections = IntersectionService(self.ctx, self.routing)
        self.stuck = StuckWatch(self.ctx)
        self.rides = RideService(self.ctx, self.dispatch)
        self.reports = VehicleReportService(
            self.ctx, self.dispatch, self.routing, self.intersections
        )
        self.perception = PerceptionService(self.ctx, self.dispatch)
        self.links = VehicleLinkService(self.ctx, self.dispatch)
        self.operator = OperatorService(self.ctx, self.dispatch, self.links)
        self.ctx.on_drive_failed = self.dispatch.drive_failed

    @property
    def store(self) -> Store:
        return self.ctx.store

    def tick(self) -> None:
        """Periodic checks (about once a second): lost links, unanswered
        commands, routes blocked by another vehicle."""
        self.links.check_links()
        self.links.check_acks()
        self.routing.check_all()
        self.intersections.check_all()
        self.stuck.check_all()

    def add_vehicle(self, vehicle_no: str) -> Vehicle:
        with self.store.transaction() as store:
            vehicle = Vehicle(id=store.next_id(), vehicle_no=vehicle_no)
            store.vehicles[vehicle.id] = vehicle
            return vehicle
