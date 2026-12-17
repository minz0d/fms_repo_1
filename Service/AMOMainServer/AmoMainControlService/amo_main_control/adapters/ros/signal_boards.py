"""Main Control drives the three ESP32 signal boards at the junction (SignalKit).

The boards run the micro-ROS firmware from SignalKit/SignalTimeline: each one
listens for std_msgs/String commands (ARM HIGH, RED, YELLOW, GREEN) on its own
`cmd` topic and reports `color=.. mode=.. command=.. result=.. head=..` on its
`state` topic about twice a second. Their micro-ROS domain is 71, so Main Control
talks to them on a bus in domain 71 (no domain bridge needed).

Every step the driver compares what each board reports with the head state of
Main Control's signal plan and sends a command only when they differ, at most
every RESEND_S per board when it repeats a command:

* a board that reports DISARMED is armed first (ARM HIGH);
* RED is sent at once;
* GREEN or YELLOW is sent only when every head that should be red reports RED,
  the same interlock as the SignalTimeline control page, so two crossing
  approaches never show green together even if a board lags.

A board that has not reported for STALE_S is offline: nothing is sent to it and
the change is logged. The robots follow /amode/signals_fms either way.
"""

from __future__ import annotations

import logging
import threading
import time
from collections.abc import Callable
from dataclasses import dataclass
from typing import Any

from amo_main_control.adapters.ros.bus import Bus, Qos

_log = logging.getLogger(__name__)

BOARD_DOMAIN = 71
# Map head -> board namespace. Board A stands at the top for traffic from the
# east, B bottom left for traffic from the north, C bottom right for traffic from
# the west (SignalTimeline README and its map positions).
BOARDS = {
    'TL-E': '/esp32_signal_demo',
    'TL-N': '/esp32_signal_demo/b',
    'TL-W': '/esp32_signal_demo/c',
}
CMD_QOS = Qos(reliable=True, depth=10)
STATE_QOS = Qos(reliable=False, depth=10)
STALE_S = 2.0
RESEND_S = 0.5
RELEASE = {'GREEN', 'YELLOW'}


def parse(text: str) -> dict[str, str]:
    return dict(item.split('=', 1) for item in text.split() if '=' in item)


@dataclass(slots=True)
class Board:
    head: str
    send: Callable[[Any], None]
    state: dict[str, str]
    seen_at: float = float('-inf')
    sent_at: float = float('-inf')
    last: str = ''
    online: bool = False


class SignalBoards:
    def __init__(
        self,
        bus: Bus,
        controller: Any,
        boards: dict[str, str] | None = None,
        string: type | None = None,
        clock: Callable[[], float] = time.monotonic,
    ) -> None:
        from amo_main_control.adapters.ros.signal_feed import string_type

        self.controller, self.clock = controller, clock
        self._kind = string or string_type()
        self._lock = threading.Lock()
        self.boards: dict[str, Board] = {}
        for head, ns in (boards or BOARDS).items():
            board = Board(head, bus.publisher(f'{ns}/cmd', self._kind, CMD_QOS), {})
            self.boards[head] = board
            bus.subscribe(
                f'{ns}/state',
                self._kind,
                STATE_QOS,
                lambda msg, board=board: self._receive(board, msg),
            )

    def _receive(self, board: Board, msg: Any) -> None:
        state = parse(msg.data)
        if not {'color', 'mode'} <= state.keys():
            return
        with self._lock:
            board.state, board.seen_at = state, self.clock()

    def status(self) -> dict[str, dict[str, Any]]:
        """Per head: what the board reports and whether it is online."""
        with self._lock:
            return {
                h: {
                    'online': b.online,
                    **{k: b.state.get(k) for k in ('color', 'mode')},
                }
                for h, b in self.boards.items()
            }

    def step(self) -> None:
        now = self.clock()
        with self._lock:
            targets = {h: self.controller.head_state(h) for h in self.boards}
            for board in self.boards.values():
                online = now - board.seen_at < STALE_S
                if online != board.online:
                    board.online = online
                    _log.info(
                        'Signal board %s %s',
                        board.head,
                        'online' if online else 'offline',
                    )
            reds_ok = all(
                b.online and b.state.get('color') == 'RED'
                for h, b in self.boards.items()
                if targets[h] == 'RED'
            )
            for head, board in self.boards.items():
                command = self._command(board, targets[head], reds_ok)
                if command and (
                    command != board.last or now - board.sent_at >= RESEND_S
                ):
                    board.send(self._kind(data=command))
                    board.sent_at, board.last = now, command

    @staticmethod
    def _command(board: Board, target: str, reds_ok: bool) -> str | None:
        if not board.online:
            return None
        if board.state.get('mode') == 'DISARMED':
            return 'ARM HIGH'
        if board.state.get('color') == target:
            return None
        if target in RELEASE and not reds_ok:
            return 'RED' if board.state.get('color') in RELEASE else None
        return target
