"""Main Control as the junction's signal master: send the phase to every robot.

Main Control runs the signal plan (the same phase cycle and timings the GUI shows)
and publishes the current head states, as std_msgs/String JSON, on
/amode/signals_fms in every vehicle domain, five times a second:

    {"heads": {"TL-W": "RED", "TL-N": "GREEN", "TL-E": "RED"},
     "phase": "NORTH_GREEN", "remaining_ms": 8200, "source": "main_control"}

On each robot a signal merger combines this with the AI PC camera's light and
publishes /amode/signals for the driving (Main Control decides; the camera can
only make it more cautious).
"""

from __future__ import annotations

import json
import threading
import time
from collections.abc import Callable, Sequence
from typing import Any

from amo_main_control.adapters.ros.bus import Bus, Qos

TOPIC = '/amode/signals_fms'
SIGNAL_QOS = Qos(reliable=False, depth=1)


def string_type() -> type:
    try:
        from std_msgs.msg import String
    except ImportError:  # Tests without ROS: any object with a `data` field.

        class String:  # noqa: D401 - stand-in
            def __init__(self, data: str = '') -> None:
                self.data = data

    return String


def message(controller: Any) -> str:
    heads = {head: controller.head_state(head) for head in sorted(controller.heads)}
    return json.dumps(
        {
            'heads': heads,
            'phase': controller.phase,
            'remaining_ms': controller.remaining_ms,
            'source': 'main_control',
        }
    )


class SignalFeed:
    def __init__(
        self,
        buses: Sequence[Bus],
        controller: Any,
        now: Callable[[], Any],
        period_s: float = 0.2,
        boards: Any = None,
    ) -> None:
        self.controller, self.now, self.period_s = controller, now, period_s
        self.boards = boards  # SignalBoards: the physical lights follow the plan.
        kind = string_type()
        self._kind = kind
        self._publish = [bus.publisher(TOPIC, kind, SIGNAL_QOS) for bus in buses]

    def step(self, dt: float) -> None:
        self.controller.step(dt, self.now())
        text = message(self.controller)
        for publish in self._publish:
            publish(self._kind(data=text))
        if self.boards is not None:
            self.boards.step()

    def run(self, stop: threading.Event) -> None:
        last = time.monotonic()
        while not stop.wait(self.period_s):
            here = time.monotonic()
            self.step(here - last)
            last = here
