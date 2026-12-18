"""FakePinky: a stand-in vehicle that speaks IF-04/05 over a bus, without motion.

It registers, takes commands on its `cmd` topic and answers like the vehicle
agent must (KC-152): result ACCEPTED, then STATE_CHANGED / DEPARTED, and on
arrival ARRIVED + COMPLETED. It moves in a straight line between map places at
`speed_mps` when `step()` is called; `arrive()` ends a drive at once (tests).
It never runs a command of an older epoch, the same command twice, or one past
its valid_until. A restart is a new process: seq counters start again and the
vehicle registers again with its own state.

Run one per ROS domain against a real Main Control (needs ROS 2 and amo_msgs):

    python -m amo_main_control.adapters.ros.fake_pinky --domain 30 --vehicle-no PINKY-01
"""

from __future__ import annotations

import argparse
import itertools
import logging
import math
import threading
import time
from collections.abc import Callable
from datetime import UTC, datetime

from amo_main_control.adapters.ros import wire
from amo_main_control.adapters.ros.bus import (
    CMD_QOS,
    EVENT_QOS,
    REGISTER,
    RESULT_QOS,
    STATUS_QOS,
    Bus,
    topic,
)

_log = logging.getLogger(__name__)

_DRIVE_STATE = {
    'PICKUP': 'TO_PICKUP',
    'DEST': 'TO_DEST',
    'DEPOT': 'TO_DEPOT',
    'CARGO_DEPOT': 'TO_CARGO_DEPOT',
}


class RegisterRefused(RuntimeError):
    pass


class FakePinky:
    def __init__(
        self,
        bus: Bus,
        vehicle_no: str,
        places: dict[str, tuple[float, float]],
        at_place: str,
        state: str = 'CHARGING',
        speed_mps: float = 0.1,
        battery_pct: float = 80.0,
        now: Callable[[], datetime] = lambda: datetime.now(UTC),
    ) -> None:
        self.bus, self.vehicle_no, self.places, self.now = bus, vehicle_no, places, now
        self.x_m, self.y_m = places[at_place]
        self.yaw_rad = 0.0
        self.state, self.speed_mps, self.battery_pct = state, speed_mps, battery_pct
        self.vehicle_id, self.epoch = 0, ''
        self.drive = None  # The MOVE_TO being driven.
        self.route: list[tuple[str, float]] = []  # Its latest route from Main Control.
        self.halted = False
        self.refuse: set[str] = set()  # Command types to reject (tests).
        self.charge_to_idle_pct = 70.0  # CHARGING -> IDLE guard (FMS 동작 명세 #2).
        self._lock = threading.RLock()
        self._subscribed: set[int] = set()
        self._pub: dict[str, Callable] = {}
        self._new_process()

    def _new_process(self) -> None:
        self._seq = {name: itertools.count(1) for name in ('result', 'event', 'status')}
        self._keys = itertools.count(1)
        self._done: set[int] = set()  # Command ids already handled.

    # Connection ------------------------------------------------------------

    def connect(self) -> None:
        """Register with Main Control, listen on cmd, say hello with a status."""
        request = self.bus.types.register_request()
        request.vehicle_no, request.state = self.vehicle_no, self.state
        response = self.bus.call(REGISTER, request)
        if not response.accepted:
            raise RegisterRefused(response.reason)
        with self._lock:
            self.vehicle_id, self.epoch = int(response.vehicle_id), response.epoch
            vid, types = self.vehicle_id, self.bus.types
            if vid not in self._subscribed:
                self.bus.subscribe(
                    topic(vid, 'cmd'), types.command, CMD_QOS, self._on_cmd
                )
                self._pub = {
                    'result': self.bus.publisher(
                        topic(vid, 'cmd_result'), types.result, RESULT_QOS
                    ),
                    'event': self.bus.publisher(
                        topic(vid, 'event'), types.event, EVENT_QOS
                    ),
                    'status': self.bus.publisher(
                        topic(vid, 'status'), types.status, STATUS_QOS
                    ),
                }
                self._subscribed.add(vid)
        self.publish_status()  # Shows Main Control that cmd is now heard.

    def restart(self, state: str = 'CHARGING') -> None:
        """Process restart: drive forgotten, counters reset, registers again."""
        with self._lock:
            self.state, self.drive, self.halted = state, None, False
            self._new_process()
        self.connect()

    # Commands --------------------------------------------------------------

    def _on_cmd(self, msg) -> None:
        with self._lock:
            if int(msg.vehicle_id) != self.vehicle_id or msg.epoch != self.epoch:
                return  # Older epoch or another vehicle: never run it.
            if int(msg.command_id) in self._done:
                return  # Same command again (redelivery): run once.
            self._done.add(int(msg.command_id))
            valid_until = wire.from_time(msg.valid_until)
            if valid_until is not None and valid_until <= self.now():
                self._result(msg, 'REJECTED', 'EXPIRED')
            elif msg.type in self.refuse:
                self._result(msg, 'REJECTED', 'REFUSED')
            else:
                self._handle(msg)

    def _handle(self, msg) -> None:
        kind = msg.type
        if kind == 'MOVE_TO' and msg.target_place_key in self.places:
            self._result(msg, 'ACCEPTED')
            self._set_state(msg, _DRIVE_STATE[msg.target_kind])
            self.drive = msg
            self.route = list(zip(msg.route_lanes, msg.route_s, strict=True))
            self._event(msg, 'DEPARTED')
        elif kind == 'APPLY_ROUTE':
            drive = self.drive
            if drive is None or int(msg.route_revision_id) != int(drive.command_id):
                self._result(msg, 'REJECTED', 'NO_DRIVE')
                return
            self._result(msg, 'ACCEPTED')
            self.route = list(zip(msg.route_lanes, msg.route_s, strict=True))
            self._event(msg, 'ROUTE_APPLIED')
            self._result(msg, 'COMPLETED', applied_revision_no=int(msg.revision_no))
        elif kind == 'ENTER_WAIT':
            self._result(msg, 'ACCEPTED')
            self._set_state(msg, msg.wait_mode)
            self._result(msg, 'COMPLETED')
        elif kind == 'STOP':
            self._result(msg, 'ACCEPTED')
            self.halted = True
            self._event(msg, 'STOPPED', stop_reason=msg.reason_code or 'OPERATOR')
            self._result(msg, 'COMPLETED')
        elif kind == 'RESUME':
            self._result(msg, 'ACCEPTED')
            self.halted = False
            self._event(msg, 'RESUMED')
            self._result(msg, 'COMPLETED')
        else:
            self._result(msg, 'REJECTED', 'UNSUPPORTED')

    # Motion (simulated) ----------------------------------------------------

    def step(self, dt: float) -> None:
        """Drive toward the target; charge in the depot."""
        with self._lock:
            if self.state == 'CHARGING':
                self.battery_pct = min(100.0, self.battery_pct + 0.5 * dt)
                if self.battery_pct >= self.charge_to_idle_pct:
                    self._set_state(None, 'IDLE')
                return
            if self.drive is None or self.halted:
                return
            tx, ty = self.places[self.drive.target_place_key]
            dx, dy = tx - self.x_m, ty - self.y_m
            gap, reach = math.hypot(dx, dy), self.speed_mps * dt
            if gap > 1e-9:
                self.yaw_rad = math.atan2(dy, dx)
            if gap <= reach:
                self.arrive()
                return
            self.x_m += dx / gap * reach
            self.y_m += dy / gap * reach
            self.battery_pct = max(0.0, self.battery_pct - 0.02 * dt)

    def arrive(self) -> None:
        with self._lock:
            command = self.drive
            if command is None:
                return
            self.x_m, self.y_m = self.places[command.target_place_key]
            self.drive = None
            self._event(command, 'ARRIVED', place_key=command.target_place_key)
            self._result(command, 'COMPLETED')
            if command.target_kind == 'DEPOT':
                self._set_state(None, 'CHARGING')  # Parked in its bay.

    def emergency_stop(self, reason: str = 'OBSTACLE') -> None:
        with self._lock:
            self.halted = True
            self._event(self.drive, 'EMERGENCY_STOP', stop_reason=reason)

    # Reports ---------------------------------------------------------------

    def publish_status(self) -> None:
        with self._lock:
            msg = self.bus.types.status()
            msg.vehicle_id, msg.epoch = self.vehicle_id, self.epoch
            msg.dispatch_id = int(self.drive.dispatch_id) if self.drive else 0
            msg.seq, msg.state = next(self._seq['status']), self.state
            msg.stop_reason = 'OPERATOR' if self.halted else 'NONE'
            msg.x_m, msg.y_m, msg.yaw_rad = self.x_m, self.y_m, self.yaw_rad
            moving = self.drive is not None and not self.halted
            msg.speed_mps = self.speed_mps if moving else 0.0
            msg.battery_pct = self.battery_pct
            msg.observed_at = wire.to_time(self.bus.types, self.now())
            self._pub['status'](msg)

    def _result(
        self, command, result: str, reason: str = '', applied_revision_no: int = -1
    ) -> None:
        msg = self.bus.types.result()
        msg.command_id, msg.vehicle_id = int(command.command_id), self.vehicle_id
        msg.epoch, msg.seq = self.epoch, next(self._seq['result'])
        msg.result, msg.reason_code = result, reason
        msg.applied_revision_no = applied_revision_no
        msg.stamp = wire.to_time(self.bus.types, self.now())
        self._pub['result'](msg)

    def _set_state(self, command, target: str) -> None:
        if self.state == target:
            return
        source, self.state = self.state, target
        self._event(command, 'STATE_CHANGED', state_from=source, state_to=target)

    def _event(self, command, kind: str, **fields: str) -> None:
        msg = self.bus.types.event()
        msg.event_key = f'{self.vehicle_no}-{self.epoch}-{next(self._keys)}'
        msg.vehicle_id, msg.epoch = self.vehicle_id, self.epoch
        msg.dispatch_id = int(command.dispatch_id) if command else 0
        msg.command_id = int(command.command_id) if command else 0
        msg.seq, msg.type = next(self._seq['event']), kind
        msg.stop_reason = fields.pop('stop_reason', 'NONE')
        for name, value in fields.items():
            setattr(msg, name, value)
        msg.occurred_at = wire.to_time(self.bus.types, self.now())
        self._pub['event'](msg)


def main() -> None:
    from amo_main_control.adapters.mock.simulator import SIM_PLACES
    from amo_main_control.adapters.ros.rclpy_bus import RclpyBus

    parser = argparse.ArgumentParser(description='Fake Pinky for IF-04/05 tests')
    parser.add_argument('--domain', type=int, required=True)
    parser.add_argument('--vehicle-no', required=True)
    parser.add_argument('--at', default='DEPOT', help='start place key')
    parser.add_argument('--speed', type=float, default=0.1, help='m/s')
    args = parser.parse_args()
    logging.basicConfig(level=logging.INFO, format='%(asctime)s %(message)s')

    bus = RclpyBus(args.domain, f'fake_{args.vehicle_no.lower().replace("-", "_")}')
    car = FakePinky(bus, args.vehicle_no, SIM_PLACES, args.at, speed_mps=args.speed)
    try:
        while True:
            try:
                car.connect()
                break
            except (TimeoutError, RegisterRefused) as error:
                _log.warning('register failed (%s), retrying in 2 s', error)
                time.sleep(2)
        _log.info(
            '%s is vehicle %d, epoch %s', car.vehicle_no, car.vehicle_id, car.epoch
        )
        tick = 0
        while True:
            time.sleep(0.1)
            car.step(0.1)
            tick += 1
            if tick % 5 == 0:  # 2 Hz status
                car.publish_status()
    except KeyboardInterrupt:
        pass
    finally:
        bus.close()


if __name__ == '__main__':
    main()
