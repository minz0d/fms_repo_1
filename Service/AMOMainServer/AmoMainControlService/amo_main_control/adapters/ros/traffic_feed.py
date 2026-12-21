"""Traffic feed: every robot learns where the other robots are.

Each Pinky runs in its own ROS domain and cannot see the others. Main Control
hears every vehicle's status (board metres from its AMCL or route estimate, 2 Hz)
and publishes, five times a second, on /amode/traffic in every vehicle domain the
vehicles registered in the other domains, as std_msgs/String JSON:

    {"vehicles": [{"id": 2, "x": 1.20, "y": 0.14, "yaw": 3.14, "v": 0.05,
                   "state": "TO_PICKUP", "age_ms": 380}],
     "source": "main_control"}

The robot's navigation layer (fms_horizon.py) keeps its distance behind a vehicle
ahead in its lane. Reports older than MAX_AGE_S are left out.
"""

from __future__ import annotations

import json
import threading
import time
from collections.abc import Callable, Sequence
from typing import Any

from amo_main_control.adapters.ros.bus import Bus, Qos
from amo_main_control.adapters.ros.signal_feed import string_type

TOPIC = '/amode/traffic'
TRAFFIC_QOS = Qos(reliable=False, depth=1)
MAX_AGE_S = 3.0


def message(link: Any, domain: int, now: float) -> str:
    vehicles = []
    for vid, (report, heard) in sorted(dict(link.positions).items()):
        age = now - heard
        if link.domain_of(vid) == domain or not 0.0 <= age <= MAX_AGE_S:
            continue
        vehicles.append(
            {
                'id': vid,
                'x': round(report.x_m, 4),
                'y': round(report.y_m, 4),
                'yaw': round(report.yaw_rad, 4),
                'v': round(report.speed_mps, 3),
                'state': getattr(report.state, 'value', str(report.state)),
                'age_ms': round(age * 1000),
            }
        )
    return json.dumps({'vehicles': vehicles, 'source': 'main_control'})


class TrafficFeed:
    def __init__(
        self,
        link: Any,
        buses: Sequence[Bus],
        clock: Callable[[], float] = time.monotonic,
        period_s: float = 0.2,
    ) -> None:
        self.link, self.clock, self.period_s = link, clock, period_s
        self._kind = string_type()
        self._publish = [
            (bus.domain, bus.publisher(TOPIC, self._kind, TRAFFIC_QOS)) for bus in buses
        ]

    def step(self) -> None:
        now = self.clock()
        for domain, publish in self._publish:
            publish(self._kind(data=message(self.link, domain, now)))

    def run(self, stop: threading.Event) -> None:
        while not stop.wait(self.period_s):
            self.step()
