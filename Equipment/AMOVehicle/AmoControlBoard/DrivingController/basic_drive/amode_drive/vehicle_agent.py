"""Vehicle agent core: Main Control's IF-04/05 on one side, the driving brain on the other.

Main Control sends `VehicleCommand`s on /amo/vehicle_{id}/cmd (amo_msgs). The agent
turns them into brain missions (/amode/mission, amode_drive.commands) and reports
what the brain does back as `CommandResult`, `VehicleEvent` and `VehicleStatus`:

    MOVE_TO place   -> {"cmd": "start", "stops": [[from lane, s], ...route..., [to lane, s]]}
                       ACCEPTED, STATE_CHANGED (TO_PICKUP / TO_DEST / TO_DEPOT),
                       DEPARTED; when the brain says 'arrived' for this mission:
                       ARRIVED, COMPLETED (and CHARGING after a depot arrival)
    APPLY_ROUTE     -> the same drive started again through the new route's stops
                       (Main Control re-planned around another vehicle):
                       ACCEPTED, ROUTE_APPLIED, COMPLETED with applied_revision_no
    STOP / RESUME   -> {"cmd": "stop"} / {"cmd": "resume"}, STOPPED / RESUMED
    ENTER_WAIT      -> state only (WAIT_BOARDING, STOPPED_WAIT ...)

The route in a MOVE_TO or APPLY_ROUTE is the list of (lane id, distance) stops
that pin Main Control's plan down (amode_map.route.waypoints); the stops
already passed are dropped before the brain plans from where the robot is.
Without a route the brain plans its own shortest way, as before.

Rules a vehicle must keep (interfaces/amo_msgs/README.md): register on start with
its own state, publish a status right after registering, count seq per topic,
never run a command of an older epoch, the same command twice or one past its
valid_until. No ROS here: `bus` is anything with publisher / subscribe / call
(the ROS node in amode_drive/ros/vehicle_agent.py, or a test double).

The map pose comes from the brain's drive status (`map_pose`) once a map mission
has localized the robot; before that the agent reports the place it was started
at or last arrived at. Battery: volts from the Pinky, or a fixed percent the
operator sets on purpose; unknown is sent as NaN, which Main Control ignores.
"""

from __future__ import annotations

import itertools
import json
import math
import threading
from collections.abc import Callable
from datetime import UTC, datetime

_DRIVE_STATE = {
    'PICKUP': 'TO_PICKUP',
    'DEST': 'TO_DEST',
    'DEPOT': 'TO_DEPOT',
    'CARGO_DEPOT': 'TO_CARGO_DEPOT',
}
REGISTER = '/amo/register'
# Pinky Pro battery line until calibrated: 6.8 V = 0 %, 7.6 V = 100 %.
EMPTY_V, FULL_V = 6.8, 7.6
CHARGED_PCT = 70.0  # CHARGING -> IDLE guard (FMS 동작 명세 #2).


class RegisterRefused(RuntimeError):
    pass


def topic(vehicle_id: int, name: str) -> str:
    return f'/amo/vehicle_{vehicle_id}/{name}'


def percent_of(volts: float) -> float:
    return max(0.0, min(100.0, (volts - EMPTY_V) / (FULL_V - EMPTY_V) * 100.0))


def _time(types, moment: datetime):
    stamp = types.time()
    stamp.sec, stamp.nanosec = divmod(round(moment.timestamp() * 1e9), 1_000_000_000)
    return stamp


def _from_time(stamp) -> datetime | None:
    if stamp is None or (stamp.sec == 0 and stamp.nanosec == 0):
        return None
    return datetime.fromtimestamp(stamp.sec + stamp.nanosec / 1e9, UTC)


class VehicleAgent:
    def __init__(
        self,
        bus,
        vehicle_no: str,
        graph,
        at_place: str,
        send_mission: Callable[[str], None],
        state: str = 'CHARGING',
        battery_fixed_pct: float | None = None,
        now: Callable[[], datetime] = lambda: datetime.now(UTC),
    ) -> None:
        self.bus, self.vehicle_no, self.graph = bus, vehicle_no, graph
        self.send_mission, self.now = send_mission, now
        self.place = self._depot_key(at_place)
        self.state = state
        self.vehicle_id, self.epoch = 0, ''
        self.drive = None  # The MOVE_TO being driven.
        self.route: list[tuple[str, float]] = []  # Its route from Main Control.
        self.mission = ''  # Brain mission name of that drive.
        self.halted = False
        self.stop_reason = 'NONE'
        self.map_pose: tuple[float, float, float] | None = None
        self.speed = 0.0
        self.battery_pct = battery_fixed_pct
        self.battery_fixed = battery_fixed_pct is not None
        self._lock = threading.RLock()
        self._pub: dict[str, Callable] = {}
        self._subscribed: set[int] = set()
        self._seq = {n: itertools.count(1) for n in ('result', 'event', 'status')}
        self._keys = itertools.count(1)
        self._done: set[int] = set()
        self._restarted_at = None  # Last time we re-sent a start to the brain.

    def _depot_key(self, place: str) -> str:
        """Bays D1-D4 are off the lane graph: the depot aisle stands for them."""
        if place not in self.graph.places:
            raise ValueError(f'unknown place {place}')
        if self.graph.places[place][1] is None and 'DEPOT' in self.graph.places:
            return 'DEPOT'
        return place

    # Connection ------------------------------------------------------------

    def connect(self) -> None:
        request = self.bus.types.register_request()
        request.vehicle_no, request.state = self.vehicle_no, self.state
        response = self.bus.call(REGISTER, request)
        if not response.accepted:
            raise RegisterRefused(response.reason)
        with self._lock:
            self.vehicle_id, self.epoch = int(response.vehicle_id), response.epoch
            vid, types = self.vehicle_id, self.bus.types
            if vid not in self._subscribed:
                self._pub = {
                    'result': self.bus.publisher(
                        topic(vid, 'cmd_result'), types.result
                    ),
                    'event': self.bus.publisher(topic(vid, 'event'), types.event),
                    'status': self.bus.publisher(topic(vid, 'status'), types.status),
                }
                self.bus.subscribe(topic(vid, 'cmd'), types.command, self.on_cmd)
                self._subscribed.add(vid)
        self.publish_status()  # Main Control sends waiting commands after this.

    # Main Control -> agent -------------------------------------------------

    def on_cmd(self, msg) -> None:
        with self._lock:
            if int(msg.vehicle_id) != self.vehicle_id or msg.epoch != self.epoch:
                return
            command_id = int(msg.command_id)
            if command_id in self._done:
                return
            self._done.add(command_id)
            valid_until = _from_time(msg.valid_until)
            if valid_until is not None and valid_until <= self.now():
                self._result(msg, 'REJECTED', 'EXPIRED')
                return
            kind = msg.type
            if kind == 'MOVE_TO':
                self._move_to(msg)
            elif kind == 'APPLY_ROUTE':
                self._apply_route(msg)
            elif kind == 'ENTER_WAIT':
                self._result(msg, 'ACCEPTED')
                self._set_state(msg, msg.wait_mode)
                self._result(msg, 'COMPLETED')
            elif kind == 'STOP':
                self._result(msg, 'ACCEPTED')
                self.send_mission(json.dumps({'cmd': 'stop'}))
                self.halted = True
                self.stop_reason = getattr(msg, 'reason_code', '') or 'OPERATOR'
                self._event(msg, 'STOPPED', stop_reason=self.stop_reason)
                self._result(msg, 'COMPLETED')
            elif kind == 'RESUME':
                self._result(msg, 'ACCEPTED')
                self.send_mission(json.dumps({'cmd': 'resume'}))
                self.halted = False
                self._event(msg, 'RESUMED')
                self._result(msg, 'COMPLETED')
            else:
                self._result(msg, 'REJECTED', 'UNSUPPORTED')

    def _move_to(self, msg) -> None:
        target = msg.target_place_key
        if target not in self.graph.places or msg.target_kind not in _DRIVE_STATE:
            self._result(msg, 'REJECTED', 'UNKNOWN_PLACE')
            return
        target = self._depot_key(target)
        start = self._here()
        goal = self.graph.access(target)
        self._result(msg, 'ACCEPTED')
        self._set_state(msg, _DRIVE_STATE[msg.target_kind])
        self.drive, self.mission = msg, f'cmd-{int(msg.command_id)}'
        self.route = self._route_of(msg)
        self._restarted_at = None
        self._event(msg, 'DEPARTED', place_key=self.place)
        if start[0] == goal[0] and abs(start[1] - goal[1]) < 0.03:
            self._arrive()  # Already there.
            return
        self._start_drive(msg)

    def _route_of(self, msg) -> list[tuple[str, float]]:
        """The route stops on a command, if they are all on this map."""
        lanes = list(getattr(msg, 'route_lanes', ()) or ())
        dists = list(getattr(msg, 'route_s', ()) or ())
        if not lanes or len(lanes) != len(dists):
            return []
        if any(lane not in self.graph.lanes for lane in lanes):
            return []
        return [(str(lane), float(s)) for lane, s in zip(lanes, dists, strict=True)]

    def _apply_route(self, msg) -> None:
        drive = self.drive
        if drive is None or int(msg.route_revision_id) != int(drive.command_id):
            self._result(msg, 'REJECTED', 'NO_DRIVE')
            return
        route = self._route_of(msg)
        if not route:
            self._result(msg, 'REJECTED', 'BAD_ROUTE')
            return
        self._result(msg, 'ACCEPTED')
        self.route = route
        self._start_drive(drive)  # Same mission name: arrival logic is unchanged.
        self._event(msg, 'ROUTE_APPLIED', revision_no=int(msg.revision_no))
        self._result(msg, 'COMPLETED', applied_revision_no=int(msg.revision_no))

    def _stops_ahead(self, here: tuple[str, float]) -> list[tuple[str, float]]:
        """Route stops still ahead: those after the lane we are on (all if off it)."""
        lanes = [lane for lane, _ in self.route]
        if here[0] not in lanes:
            return list(self.route)
        i = lanes.index(here[0])
        if self.route[i][1] > here[1] + 1e-6:
            return list(self.route[i:])
        return list(self.route[i + 1 :])

    def _start_drive(self, msg) -> None:
        """Tell the brain to drive the current command from where we are now."""
        start = self._here()
        goal = self.graph.access(self._depot_key(msg.target_place_key))
        stops = self._stops_ahead(start) if self.route else []
        if not stops or stops[-1][0] != goal[0] or abs(stops[-1][1] - goal[1]) > 1e-3:
            stops.append(goal)
        mission = {
            'cmd': 'start',
            'name': self.mission,
            'stops': [
                [start[0], round(start[1], 3)],
                *[[lane, round(s, 3)] for lane, s in stops],
            ],
        }
        self.send_mission(json.dumps(mission))

    def _at_target(self, tol_m: float = 0.10) -> bool:
        """Is the brain's map pose within tol_m of the current drive's target?"""
        if self.map_pose is None or self.drive is None:
            return False
        key = self._depot_key(self.drive.target_place_key)
        (tx, ty), _ = self.graph.places[key]
        return math.hypot(self.map_pose[0] - tx, self.map_pose[1] - ty) <= tol_m

    def _here(self) -> tuple[str, float]:
        """Lane and distance to start from: the localized pose, else the place."""
        if self.map_pose is not None:
            x, y, yaw = self.map_pose
            try:
                lane, s, d = self.graph.locate((x, y), heading=yaw)
                if d < 0.1:
                    return lane, s
            except ValueError:
                pass
        return self.graph.access(self.place)

    # Brain -> agent --------------------------------------------------------

    def on_drive_status(self, info: dict) -> None:
        with self._lock:
            if not self.epoch:
                return
            pose = info.get('map_pose')
            if pose is not None and len(pose) == 3:
                self.map_pose = (float(pose[0]), float(pose[1]), float(pose[2]))
            self.speed = abs(float(info.get('v', 0.0)))
            if self.drive is None:
                return
            state, mission = info.get('state'), info.get('mission')
            if state == 'arrived' and (mission == self.mission or self._at_target()):
                self._arrive()  # By name, or by pose: labels drift across restarts.
            elif state in ('idle', 'arrived') and mission != self.mission:
                # The brain is not on our drive (it or we restarted): start it again,
                # at most once every 2 s so a slow brain is not flooded.
                now = self.now()
                if (
                    self._restarted_at is None
                    or (now - self._restarted_at).total_seconds() >= 2.0
                ):
                    self._restarted_at = now
                    self._start_drive(self.drive)

    def on_battery_volts(self, volts: float) -> None:
        if not self.battery_fixed and volts > 0:
            self.battery_pct = percent_of(volts)

    def _arrive(self) -> None:
        command = self.drive
        target = self._depot_key(command.target_place_key)
        self.drive, self.mission, self.place = None, '', target
        self.route = []
        self._event(command, 'ARRIVED', place_key=target)
        self._result(command, 'COMPLETED')
        if command.target_kind == 'DEPOT':
            self._set_state(None, 'CHARGING')

    def step(self) -> None:
        """Periodic: a charged vehicle in the depot becomes IDLE."""
        with self._lock:
            if not self.epoch:
                return  # Not registered yet: nothing to report to.
            charged = self.battery_pct is not None and self.battery_pct >= CHARGED_PCT
            if self.state == 'CHARGING' and charged:
                self._set_state(None, 'IDLE')

    # Reports ---------------------------------------------------------------

    def publish_status(self) -> None:
        with self._lock:
            if not self.epoch:
                return
            msg = self.bus.types.status()
            msg.vehicle_id, msg.epoch = self.vehicle_id, self.epoch
            msg.dispatch_id = int(self.drive.dispatch_id) if self.drive else 0
            msg.seq, msg.state = next(self._seq['status']), self.state
            msg.stop_reason = self.stop_reason if self.halted else 'NONE'
            if self.map_pose is not None:
                msg.x_m, msg.y_m, msg.yaw_rad = self.map_pose
            else:
                (msg.x_m, msg.y_m), msg.yaw_rad = self.graph.places[self.place][0], 0.0
            msg.speed_mps = 0.0 if self.halted else self.speed
            msg.battery_pct = math.nan if self.battery_pct is None else self.battery_pct
            msg.observed_at = _time(self.bus.types, self.now())
            self._pub['status'](msg)

    def _result(
        self, command, result: str, reason: str = '', applied_revision_no: int = -1
    ) -> None:
        msg = self.bus.types.result()
        msg.command_id, msg.vehicle_id = int(command.command_id), self.vehicle_id
        msg.epoch, msg.seq = self.epoch, next(self._seq['result'])
        msg.result, msg.reason_code = result, reason
        msg.applied_revision_no = applied_revision_no
        msg.stamp = _time(self.bus.types, self.now())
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
            setattr(msg, name, value)  # state_from / state_to / place_key / revision_no
        msg.occurred_at = _time(self.bus.types, self.now())
        self._pub['event'](msg)
