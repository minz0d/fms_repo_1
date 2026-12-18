"""Shared test world: an FMS with 2 mock vehicles, IDLE at S3 and S4."""

from datetime import UTC, datetime, timedelta

from amo_main_control.adapters.mock.mock_vehicle import MockVehicleLink
from amo_main_control.adapters.mock.routes import StraightLineRoutes
from amo_main_control.application.fms import Fms

# v0.2 schematic coordinates of S1-S4 (demo seed); DEPOT is a placeholder.
PLACES = {
    'S1': (0.516, 0.913),
    'S2': (1.843, 0.913),
    'S3': (0.653, 0.427),
    'S4': (2.085, 0.255),
    'DEPOT': (0.2, 0.2),
}


class Clock:
    def __init__(self) -> None:
        self.t = datetime(2026, 12, 8, 9, 0, tzinfo=UTC)

    def __call__(self) -> datetime:
        return self.t

    def advance(self, seconds: float) -> None:
        self.t += timedelta(seconds=seconds)


def start_fms(link: MockVehicleLink, clock: Clock, store=None) -> Fms:
    """Start Main Control on a store; the vehicles in `link` keep running."""
    fms = Fms(link, StraightLineRoutes(PLACES, speed_mps=0.1), clock, store=store)
    link.attach(fms.reports, fms.links)
    return fms


def build_world(store=None):
    clock = Clock()
    link = MockVehicleLink(PLACES)
    fms = start_fms(link, clock, store)
    for no in ('PINKY-01', 'PINKY-02'):
        fms.add_vehicle(no)
    car1 = link.connect('PINKY-01', 'S3')
    car2 = link.connect('PINKY-02', 'S4')
    link.publish_status()
    for car in (car1, car2):
        link.finish_charging(car.vehicle_id)
    return fms, link, clock, car1, car2
