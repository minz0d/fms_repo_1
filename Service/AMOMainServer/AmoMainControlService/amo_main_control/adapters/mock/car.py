"""State of one mock vehicle."""

from __future__ import annotations

import itertools
from dataclasses import dataclass, field

from amo_main_control.application.messages import VehicleCommand
from amo_main_control.domain.enums import CommandType, VehicleState


@dataclass
class MockCar:
    vehicle_id: int
    vehicle_no: str
    epoch: str
    x_m: float
    y_m: float
    state: VehicleState = VehicleState.CHARGING
    battery_v: float = 7.5
    yaw_rad: float = 0.0  # Heading, counter-clockwise from the map x axis.
    speed_mps: float = 0.0
    # One counter per report stream (event, command result, status).
    event_seq: itertools.count = field(default_factory=lambda: itertools.count(1))
    result_seq: itertools.count = field(default_factory=lambda: itertools.count(1))
    status_seq: itertools.count = field(default_factory=lambda: itertools.count(1))
    drive: VehicleCommand | None = None  # MOVE_TO in progress
    route: tuple[tuple[str, float], ...] = ()  # Its latest route from Main Control.
    halted: bool = False  # Stopped (operator or emergency) until RESUME.
    refuse: set[CommandType] = field(default_factory=set)  # Answer REJECTED.
