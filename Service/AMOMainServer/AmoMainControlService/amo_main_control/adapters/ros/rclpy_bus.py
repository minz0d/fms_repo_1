"""RclpyBus: one ROS 2 domain with its own rclpy context, node and executor thread.

Pinky 1-4 live in domains 30-33, so Main Control opens one RclpyBus per domain
(Interface Specification v2, IF-04/05). Needs ROS 2 Jazzy and the built
amo_msgs package on the path (`source install/setup.bash`); nothing here is
imported unless a bus is created.
"""

from __future__ import annotations

import threading
from collections.abc import Callable
from typing import Any

from amo_main_control.adapters.ros.bus import Qos
from amo_main_control.adapters.ros.msgs import Types, amo_msgs_types


class RclpyBus:
    def __init__(self, domain: int, node_name: str, types: Types | None = None) -> None:
        import rclpy
        from rclpy.context import Context
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.signals import SignalHandlerOptions

        self.domain = domain
        self.types = types or amo_msgs_types()
        self._rclpy = rclpy
        self.context = Context()
        # No rclpy signal handlers: Ctrl+C belongs to uvicorn / the caller.
        rclpy.init(
            context=self.context,
            domain_id=domain,
            signal_handler_options=SignalHandlerOptions.NO,
        )
        self.node = rclpy.create_node(node_name, context=self.context)
        self.executor = SingleThreadedExecutor(context=self.context)
        self.executor.add_node(self.node)
        self._clients: dict[str, Any] = {}
        self._keep: list[Any] = []  # Publishers, subscriptions, services.
        self._thread = threading.Thread(
            target=self._spin, name=f'ros-domain-{domain}', daemon=True
        )
        self._thread.start()

    def _spin(self) -> None:
        try:
            self.executor.spin()
        except Exception:  # noqa: BLE001  shutdown raises in some versions
            pass

    def _profile(self, qos: Qos):
        from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy

        return QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=qos.depth,
            reliability=(
                ReliabilityPolicy.RELIABLE
                if qos.reliable
                else ReliabilityPolicy.BEST_EFFORT
            ),
        )

    def publisher(self, name: str, kind: type, qos: Qos) -> Callable[[Any], None]:
        pub = self.node.create_publisher(kind, name, self._profile(qos))
        self._keep.append(pub)
        return pub.publish

    def subscribe(
        self, name: str, kind: type, qos: Qos, callback: Callable[[Any], None]
    ) -> None:
        sub = self.node.create_subscription(kind, name, callback, self._profile(qos))
        self._keep.append(sub)

    def serve(self, name: str, handler: Callable[[Any, Any], Any]) -> None:
        self._keep.append(
            self.node.create_service(self.types.register_srv, name, handler)
        )

    def call(self, name: str, request: Any, timeout_s: float = 2.0) -> Any:
        """Blocking call; never from this bus's own callbacks (one executor thread)."""
        client = self._clients.get(name)
        if client is None:
            client = self.node.create_client(self.types.register_srv, name)
            self._clients[name] = client
        if not client.wait_for_service(timeout_sec=timeout_s):
            raise TimeoutError(f'{name} not available in domain {self.domain}')
        done = threading.Event()
        future = client.call_async(request)
        future.add_done_callback(lambda _: done.set())
        if not done.wait(timeout_s):
            raise TimeoutError(f'{name} gave no answer in domain {self.domain}')
        return future.result()

    def close(self) -> None:
        self.executor.shutdown()
        self.node.destroy_node()
        if self._rclpy.ok(context=self.context):
            self._rclpy.shutdown(context=self.context)
        self._thread.join(timeout=2)
