"""Vehicle agent core: IF-04 commands to brain missions, brain status to IF-05."""

import json
import math
import unittest
from dataclasses import dataclass, field
from datetime import UTC, datetime, timedelta

from amode_drive.vehicle_agent import RegisterRefused, VehicleAgent, topic
from amode_map.export import to_dict
from amode_map.graph import RoadGraph
from amode_map.route import plan, waypoints

GRAPH = RoadGraph(to_dict())
T0 = datetime(2026, 12, 14, 9, 0, tzinfo=UTC)


@dataclass
class Time:
    sec: int = 0
    nanosec: int = 0


@dataclass
class Msg:
    """Accepts any field, like the generated amo_msgs classes do for theirs."""

    fields: dict = field(default_factory=dict)

    def __getattr__(self, name):
        try:
            return self.__dict__['fields'][name]
        except KeyError:
            raise AttributeError(name) from None

    def __setattr__(self, name, value):
        if name == 'fields':
            super().__setattr__(name, value)
        else:
            self.fields[name] = value


class Types:
    command = result = event = status = register_request = Msg
    time = Time


class Bus:
    def __init__(self, accept=True) -> None:
        self.types, self.accept = Types(), accept
        self.out: list[tuple[str, Msg]] = []
        self.subs = {}

    def publisher(self, name, kind):
        return lambda msg: self.out.append((name, msg))

    def subscribe(self, name, kind, callback):
        self.subs[name] = callback

    def call(self, name, request):
        reply = Msg()
        reply.accepted, reply.reason = self.accept, '' if self.accept else 'UNKNOWN'
        reply.vehicle_id, reply.epoch = 7, 'e1'
        self.request = request
        return reply

    def sent(self, kind):
        return [m for n, m in self.out if n == topic(7, kind)]


def command(cid, kind, **f):
    msg = Msg()
    msg.command_id, msg.vehicle_id, msg.dispatch_id, msg.epoch = cid, 7, 3, 'e1'
    msg.type, msg.target_kind, msg.target_place_key, msg.wait_mode = kind, '', '', ''
    msg.valid_until = Time(int((T0 + timedelta(seconds=30)).timestamp()), 0)
    for k, v in f.items():
        setattr(msg, k, v)
    return msg


class AgentTest(unittest.TestCase):
    def setUp(self) -> None:
        self.bus, self.missions = Bus(), []
        self.now = T0
        self.agent = VehicleAgent(
            self.bus, 'PINKY-01', GRAPH, 'D1', self.missions.append,
            battery_fixed_pct=80.0, now=lambda: self.now,
        )  # fmt: skip
        self.agent.connect()

    def cmd(self, msg):
        self.bus.subs[topic(7, 'cmd')](msg)

    def test_registers_with_its_state_and_says_hello(self) -> None:
        self.assertEqual(self.bus.request.state, 'CHARGING')
        status = self.bus.sent('status')
        self.assertEqual(len(status), 1)
        self.assertEqual(status[0].epoch, 'e1')
        self.assertEqual((status[0].x_m, status[0].y_m), GRAPH.places['DEPOT'][0])

    def test_refused_registration_raises(self) -> None:
        agent = VehicleAgent(Bus(accept=False), 'PINKY-09', GRAPH, 'S1', print)
        with self.assertRaises(RegisterRefused):
            agent.connect()

    def test_move_to_starts_a_mission_and_arrival_completes_it(self) -> None:
        self.agent.step()  # 80 % -> CHARGING becomes IDLE.
        self.assertEqual(self.agent.state, 'IDLE')
        self.cmd(command(11, 'MOVE_TO', target_kind='PICKUP', target_place_key='S8'))
        mission = json.loads(self.missions[-1])
        self.assertEqual(mission['cmd'], 'start')
        self.assertEqual(mission['name'], 'cmd-11')
        self.assertEqual(mission['stops'][0][0], GRAPH.access('DEPOT')[0])
        self.assertEqual(mission['stops'][1][0], GRAPH.access('S8')[0])
        self.assertEqual(self.agent.state, 'TO_PICKUP')

        self.agent.on_drive_status({'state': 'drive', 'mission': 'cmd-11', 'v': 0.1})
        self.assertIsNotNone(self.agent.drive)
        self.agent.on_drive_status(
            {'state': 'arrived', 'mission': 'cmd-11', 'map_pose': [1.3, 0.14, 3.14]}
        )
        self.assertIsNone(self.agent.drive)
        self.assertEqual(self.agent.place, 'S8')
        results = [(r.command_id, r.result) for r in self.bus.sent('cmd_result')]
        self.assertEqual(results, [(11, 'ACCEPTED'), (11, 'COMPLETED')])
        events = [e.type for e in self.bus.sent('event')]
        self.assertEqual(
            events, ['STATE_CHANGED', 'STATE_CHANGED', 'DEPARTED', 'ARRIVED']
        )
        self.agent.publish_status()
        self.assertEqual(self.bus.sent('status')[-1].x_m, 1.3)  # Map pose now.

    def test_arrival_by_pose_counts_even_under_another_mission_name(self) -> None:
        self.cmd(command(11, 'MOVE_TO', target_kind='PICKUP', target_place_key='S8'))
        (tx, ty), _ = GRAPH.places['S8']
        self.agent.on_drive_status(
            {'state': 'arrived', 'mission': 'cmd-OLD', 'map_pose': [tx + 0.02, ty, 0.0]}
        )
        self.assertIsNone(self.agent.drive)
        self.assertEqual(self.agent.place, 'S8')

    def test_brain_on_other_mission_gets_the_drive_again(self) -> None:
        self.cmd(command(11, 'MOVE_TO', target_kind='PICKUP', target_place_key='S8'))
        sent_before = len(self.missions)
        # Brain reports it finished some other mission, far from our target.
        self.agent.on_drive_status(
            {'state': 'arrived', 'mission': 'cmd-OLD', 'map_pose': [0.3, 1.5, 0.0]}
        )
        self.assertEqual(len(self.missions), sent_before + 1)
        self.assertEqual(json.loads(self.missions[-1])['name'], 'cmd-11')
        self.assertIsNotNone(self.agent.drive)  # Still driving.
        self.agent.on_drive_status(
            {'state': 'arrived', 'mission': 'cmd-OLD', 'map_pose': [0.3, 1.5, 0.0]}
        )
        self.assertEqual(len(self.missions), sent_before + 1)  # Not within 2 s.

    def test_arrival_of_another_mission_is_ignored(self) -> None:
        self.cmd(command(11, 'MOVE_TO', target_kind='PICKUP', target_place_key='S8'))
        self.agent.on_drive_status({'state': 'arrived', 'mission': 'LK5'})
        self.assertIsNotNone(self.agent.drive)  # No pose: not an arrival of ours.

    def test_depot_arrival_ends_charging(self) -> None:
        self.cmd(command(12, 'MOVE_TO', target_kind='DEPOT', target_place_key='D3'))
        self.agent.on_drive_status({'state': 'arrived', 'mission': 'cmd-12'})
        # Started at the depot already: no mission, arrives at once.
        self.assertEqual(self.agent.state, 'CHARGING')

    def test_stop_and_resume_reach_the_brain(self) -> None:
        self.cmd(command(13, 'STOP'))
        self.cmd(command(14, 'RESUME'))
        self.assertEqual(
            [json.loads(m)['cmd'] for m in self.missions], ['stop', 'resume']
        )
        self.assertEqual(
            [e.type for e in self.bus.sent('event')], ['STOPPED', 'RESUMED']
        )

    def test_old_epoch_duplicate_and_expired_commands_do_not_run(self) -> None:
        self.cmd(command(15, 'STOP', epoch='e0'))
        self.assertEqual(self.missions, [])
        self.cmd(command(16, 'STOP'))
        self.cmd(command(16, 'STOP'))
        self.assertEqual(len(self.missions), 1)
        self.now = T0 + timedelta(seconds=31)
        self.cmd(command(17, 'RESUME'))
        last = self.bus.sent('cmd_result')[-1]
        self.assertEqual((last.result, last.reason_code), ('REJECTED', 'EXPIRED'))

    def _route(self, a: str, b: str):
        route = plan(GRAPH, GRAPH.access(a), GRAPH.access(b))
        stops = waypoints(GRAPH, route)
        return [lane for lane, _ in stops], [s for _, s in stops]

    def test_move_to_with_a_route_drives_through_its_stops(self) -> None:
        lanes, dists = self._route('DEPOT', 'S2')
        self.cmd(
            command(
                21,
                'MOVE_TO',
                target_kind='PICKUP',
                target_place_key='S2',
                route_lanes=lanes,
                route_s=dists,
                route_revision_id=21,
                revision_no=1,
            )  # fmt: skip
        )
        mission = json.loads(self.missions[-1])
        self.assertEqual([s[0] for s in mission['stops'][1:]], lanes)
        self.assertEqual(mission['stops'][-1][0], GRAPH.access('S2')[0])

    def test_apply_route_restarts_the_same_mission_through_new_stops(self) -> None:
        lanes, dists = self._route('DEPOT', 'S2')
        self.cmd(
            command(
                21,
                'MOVE_TO',
                target_kind='PICKUP',
                target_place_key='S2',
                route_lanes=lanes,
                route_s=dists,
                route_revision_id=21,
                revision_no=1,
            )  # fmt: skip
        )
        # Driving: the brain's pose is on the second lane of the route now.
        x, y, yaw = GRAPH.lanes[lanes[0]].at(0.1)
        self.agent.on_drive_status(
            {'state': 'drive', 'mission': 'cmd-21', 'map_pose': [x, y, yaw]}
        )
        new_lanes, new_dists = self._route('S1', 'S2')  # Another way to S2.
        self.cmd(
            command(
                22,
                'APPLY_ROUTE',
                target_place_key='S2',
                route_lanes=new_lanes,
                route_s=new_dists,
                route_revision_id=21,
                revision_no=2,
            )  # fmt: skip
        )
        mission = json.loads(self.missions[-1])
        self.assertEqual(mission['name'], 'cmd-21')  # The drive did not change.
        self.assertEqual(mission['stops'][0][0], lanes[0])  # From where we are.
        self.assertEqual(mission['stops'][-1][0], GRAPH.access('S2')[0])
        results = [(r.command_id, r.result) for r in self.bus.sent('cmd_result')]
        self.assertEqual(results[-2:], [(22, 'ACCEPTED'), (22, 'COMPLETED')])
        self.assertEqual(self.bus.sent('cmd_result')[-1].applied_revision_no, 2)
        self.assertEqual(self.bus.sent('event')[-1].type, 'ROUTE_APPLIED')

    def test_apply_route_without_that_drive_is_rejected(self) -> None:
        lanes, dists = self._route('DEPOT', 'S2')
        self.cmd(
            command(
                30,
                'APPLY_ROUTE',
                target_place_key='S2',
                route_lanes=lanes,
                route_s=dists,
                route_revision_id=29,
                revision_no=2,
            )  # fmt: skip
        )
        last = self.bus.sent('cmd_result')[-1]
        self.assertEqual((last.result, last.reason_code), ('REJECTED', 'NO_DRIVE'))
        self.assertEqual(self.missions, [])

    def test_passed_route_stops_are_dropped_on_a_restart(self) -> None:
        lanes, dists = self._route('DEPOT', 'S2')
        self.cmd(
            command(
                21,
                'MOVE_TO',
                target_kind='PICKUP',
                target_place_key='S2',
                route_lanes=lanes,
                route_s=dists,
                route_revision_id=21,
                revision_no=1,
            )  # fmt: skip
        )
        # The robot is past the second stop; the brain lost the mission.
        x, y, yaw = GRAPH.lanes[lanes[1]].at(dists[1] + 0.1)
        self.agent.on_drive_status(
            {'state': 'idle', 'mission': None, 'map_pose': [x, y, yaw]}
        )
        mission = json.loads(self.missions[-1])
        self.assertEqual([s[0] for s in mission['stops'][1:]], lanes[2:])

    def test_unknown_place_is_rejected(self) -> None:
        self.cmd(command(18, 'MOVE_TO', target_kind='DEST', target_place_key='S99'))
        last = self.bus.sent('cmd_result')[-1]
        self.assertEqual((last.result, last.reason_code), ('REJECTED', 'UNKNOWN_PLACE'))

    def test_nothing_is_reported_before_registration(self) -> None:
        bus = Bus()
        agent = VehicleAgent(
            bus, 'PINKY-01', GRAPH, 'D1', print, battery_fixed_pct=90.0, now=lambda: T0
        )
        agent.step()  # Would become IDLE and publish an event once registered.
        agent.publish_status()
        agent.on_drive_status({'state': 'arrived', 'mission': 'x'})
        self.assertEqual(bus.out, [])
        self.assertEqual(agent.state, 'CHARGING')
        agent.connect()
        agent.step()
        self.assertEqual(agent.state, 'IDLE')

    def test_unknown_battery_is_sent_as_nan(self) -> None:
        bus = Bus()
        agent = VehicleAgent(bus, 'PINKY-01', GRAPH, 'S1', print, now=lambda: T0)
        agent.connect()
        self.assertTrue(math.isnan(bus.sent('status')[0].battery_pct))
        agent.on_battery_volts(7.2)
        agent.publish_status()
        self.assertAlmostEqual(bus.sent('status')[-1].battery_pct, 50.0)


if __name__ == '__main__':
    unittest.main()
