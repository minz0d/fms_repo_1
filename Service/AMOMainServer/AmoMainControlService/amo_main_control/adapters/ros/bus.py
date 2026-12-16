"""One ROS domain as seen by the vehicle link: topics and one service.

`Bus` is what RosVehicleLink and FakePinky need. `MemoryBus` keeps every
message in a queue until `pump()`, so a test decides when (and whether, and in
which order) messages arrive. Services are called directly, like a blocking
rclpy client call that succeeds.
"""

from __future__ import annotations

from collections import defaultdict, deque
from collections.abc import Callable
from dataclasses import dataclass
from typing import Any, Protocol

from amo_main_control.adapters.ros.msgs import STAND_INS, Types


@dataclass(frozen=True, slots=True)
class Qos:
    reliable: bool
    depth: int


# Interface Specification v2, IF-04 / IF-05 table.
CMD_QOS = Qos(reliable=True, depth=10)
RESULT_QOS = Qos(reliable=True, depth=10)
EVENT_QOS = Qos(reliable=True, depth=50)
STATUS_QOS = Qos(reliable=False, depth=1)
REGISTER = '/amo/register'


def topic(vehicle_id: int, name: str) -> str:
    return f'/amo/vehicle_{vehicle_id}/{name}'


class Bus(Protocol):
    domain: int
    types: Types

    def publisher(self, name: str, kind: type, qos: Qos) -> Callable[[Any], None]: ...

    def subscribe(
        self, name: str, kind: type, qos: Qos, callback: Callable[[Any], None]
    ) -> None: ...

    def serve(self, name: str, handler: Callable[[Any, Any], Any]) -> None: ...

    def call(self, name: str, request: Any, timeout_s: float = 2.0) -> Any: ...

    def close(self) -> None: ...


class MemoryBus:
    """In-process bus for tests. Messages wait in `queue` until `pump()`."""

    def __init__(self, domain: int, types: Types = STAND_INS) -> None:
        self.domain, self.types = domain, types
        self.queue: deque[tuple[str, Any]] = deque()
        self._subs: dict[str, list[Callable[[Any], None]]] = defaultdict(list)
        self._services: dict[str, Callable[[Any, Any], Any]] = {}
        self.drop: Callable[[str, Any], bool] = lambda name, msg: False
        self.published: list[tuple[str, Any]] = []

    def publisher(self, name: str, kind: type, qos: Qos) -> Callable[[Any], None]:
        def publish(msg: Any) -> None:
            self.published.append((name, msg))
            if not self.drop(name, msg):
                self.queue.append((name, msg))

        return publish

    def subscribe(
        self, name: str, kind: type, qos: Qos, callback: Callable[[Any], None]
    ) -> None:
        self._subs[name].append(callback)

    def serve(self, name: str, handler: Callable[[Any, Any], Any]) -> None:
        self._services[name] = handler

    def call(self, name: str, request: Any, timeout_s: float = 2.0) -> Any:
        handler = self._services.get(name)
        if handler is None:
            raise TimeoutError(f'no service {name} in domain {self.domain}')
        return handler(request, self.types.register_response())

    def pump(self, limit: int = 10_000) -> int:
        """Deliver queued messages (and those they cause); return how many."""
        done = 0
        while self.queue and done < limit:
            name, msg = self.queue.popleft()
            for callback in list(self._subs.get(name, ())):
                callback(msg)
            done += 1
        return done

    def close(self) -> None:
        self._subs.clear()
        self._services.clear()
