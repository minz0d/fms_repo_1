"""amo_vehicle_agent: connects one Pinky's driving brain to Main Control (KC-152).

Runs in the Pinky's ROS domain (PINKY-01 = 30 ...), next to brain_node, on a
machine where amo_msgs is built and sourced:

    source /opt/ros/jazzy/setup.bash && source ~/amo_ws/install/setup.bash
    export ROS_DOMAIN_ID=30 PYTHONPATH=<basic_drive>:<repo>/maps:$PYTHONPATH
    python3 -m amode_drive.ros.vehicle_agent --ros-args \\
        -p vehicle_no:=PINKY-01 -p at_place:=D1 -p battery_topic:=/battery/voltage

Topics: Main Control's /amo/vehicle_{id}/cmd|cmd_result|event|status and
/amo/register; the brain's /amode/mission (out) and /amode/drive_status (in).
Battery from `battery_topic` (std_msgs/Float32 volts when the name ends in
/voltage, as the Pinky bringup publishes, else sensor_msgs/BatteryState), or
`battery_fixed_pct`
set by the operator for a test. The logic is amode_drive.vehicle_agent.
"""

from __future__ import annotations

import json
import threading
import time

import rclpy
from amode_map.export import to_dict
from amode_map.graph import RoadGraph
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

from amode_drive.vehicle_agent import RegisterRefused, VehicleAgent

# Interface Specification v2, IF-04/05.
_QOS = {'cmd': (True, 10), 'cmd_result': (True, 10), 'event': (True, 50)}
_STATUS_QOS = (False, 1)


def _profile(reliable: bool, depth: int) -> QoSProfile:
    return QoSProfile(
        history=HistoryPolicy.KEEP_LAST,
        depth=depth,
        reliability=ReliabilityPolicy.RELIABLE
        if reliable
        else ReliabilityPolicy.BEST_EFFORT,
    )


class _Types:
    def __init__(self) -> None:
        from amo_msgs.msg import (
            CommandResult,
            VehicleCommand,
            VehicleEvent,
            VehicleStatus,
        )
        from amo_msgs.srv import Register
        from builtin_interfaces.msg import Time

        self.command, self.result, self.event = (
            VehicleCommand,
            CommandResult,
            VehicleEvent,
        )
        self.status, self.time, self.srv = VehicleStatus, Time, Register
        self.register_request = Register.Request


class AgentNode(Node):
    """Bus for VehicleAgent: publishers, subscriptions and the register call."""

    def __init__(self) -> None:
        super().__init__('amo_vehicle_agent')
        self.declare_parameter('vehicle_no', 'PINKY-01')
        self.declare_parameter('at_place', 'DEPOT')
        self.declare_parameter('state', 'CHARGING')
        self.declare_parameter('battery_topic', '')
        self.declare_parameter('battery_fixed_pct', -1.0)
        self.declare_parameter('map_json', '')
        self.types = _Types()
        self._client = self.create_client(self.types.srv, '/amo/register')
        self._keep: list = []
        p = {n: self.get_parameter(n).value for n in (
            'vehicle_no', 'at_place', 'state', 'battery_topic', 'battery_fixed_pct',
            'map_json',
        )}  # fmt: skip
        doc = json.load(open(p['map_json'])) if p['map_json'] else to_dict()
        mission = self.create_publisher(String, '/amode/mission', 10)
        fixed = p['battery_fixed_pct']
        self.agent = VehicleAgent(
            self,
            p['vehicle_no'],
            RoadGraph(doc),
            p['at_place'],
            lambda text: mission.publish(String(data=text)),
            state=p['state'],
            battery_fixed_pct=fixed if fixed >= 0 else None,
        )
        if fixed >= 0:
            self.get_logger().warning(f'battery fixed at {fixed:.0f} % (test only)')
        self.create_subscription(String, '/amode/drive_status', self._on_drive, 10)
        if p['battery_topic']:
            self._subscribe_battery(p['battery_topic'])
        self.create_timer(0.5, self._tick)  # 2 Hz status

    def _subscribe_battery(self, name: str) -> None:
        """Volts as sensor_msgs/BatteryState or std_msgs/Float32 (Pinky bringup)."""
        from std_msgs.msg import Float32

        if name.endswith('/voltage'):
            kind, volts = Float32, lambda m: float(m.data)
        else:
            from sensor_msgs.msg import BatteryState

            kind, volts = BatteryState, lambda m: float(m.voltage)
        self.create_subscription(
            kind,
            name,
            lambda m: self.agent.on_battery_volts(volts(m)),
            _profile(False, 5),
        )

    def _on_drive(self, msg: String) -> None:
        try:
            self.agent.on_drive_status(json.loads(msg.data))
        except (ValueError, TypeError) as error:
            self.get_logger().warning(f'bad drive status: {error}')

    def _tick(self) -> None:
        try:
            self.agent.step()
            self.agent.publish_status()
        except Exception as error:  # noqa: BLE001  a report must not stop the node
            self.get_logger().error(f'report failed: {error!r}')

    # Bus for VehicleAgent ---------------------------------------------------

    def publisher(self, name: str, kind):
        qos = _QOS.get(name.rsplit('/', 1)[-1], _STATUS_QOS)
        pub = self.create_publisher(kind, name, _profile(*qos))
        self._keep.append(pub)
        return pub.publish

    def subscribe(self, name: str, kind, callback) -> None:
        qos = _QOS.get(name.rsplit('/', 1)[-1], _STATUS_QOS)
        self._keep.append(
            self.create_subscription(kind, name, callback, _profile(*qos))
        )

    def call(self, name: str, request, timeout_s: float = 3.0):
        """Blocking register call from the main thread (the executor spins elsewhere)."""
        if not self._client.wait_for_service(timeout_sec=timeout_s):
            raise TimeoutError(f'{name} not available')
        done = threading.Event()
        future = self._client.call_async(request)
        future.add_done_callback(lambda _: done.set())
        if not done.wait(timeout_s):
            raise TimeoutError(f'{name} gave no answer')
        return future.result()


def main() -> None:
    rclpy.init()
    node = AgentNode()
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    spinner = threading.Thread(target=executor.spin, daemon=True)
    spinner.start()
    log = node.get_logger()
    try:
        while rclpy.ok():
            try:
                node.agent.connect()
                break
            except (TimeoutError, RegisterRefused) as error:
                log.warning(f'register failed ({error}); retrying in 2 s')
                time.sleep(2)
        a = node.agent
        log.info(
            f'{a.vehicle_no} registered as vehicle {a.vehicle_id}, epoch {a.epoch}'
        )
        spinner.join()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
