"""Mission commands for the driving brain, as JSON text.

    {"cmd": "start", "scenario": "F2"}
    {"cmd": "start", "stops": [["top_in_a", 0.05], ["x_n_e", 0.3]]}
    {"cmd": "stop"}    hold still and raise the vision stack's emergency stop
    {"cmd": "resume"}
    {"cmd": "close", "lanes": ["top_in_b"]}   avoid closed lanes from here on
    {"cmd": "cancel"}
    {"cmd": "change", "side": "left"}   vision mode: to that lane when it is free

Main Control sends these; a person can send them with `ros2 topic pub`.
"""

from __future__ import annotations

import json
from dataclasses import dataclass

from amode_drive.scenarios import SCENARIOS

COMMANDS = frozenset({'start', 'stop', 'resume', 'close', 'cancel', 'change'})


@dataclass(frozen=True, slots=True)
class MissionCommand:
    cmd: str
    stops: tuple[tuple[str, float], ...] = ()
    lanes: frozenset[str] = frozenset()
    name: str = ''
    side: str = ''


def parse(text: str, lanes: frozenset[str] | None = None) -> MissionCommand:
    """Parse one command; raises ValueError with a reason on bad input."""
    try:
        doc = json.loads(text)
    except ValueError as e:
        raise ValueError(f'not JSON: {e}') from e
    if not isinstance(doc, dict) or doc.get('cmd') not in COMMANDS:
        raise ValueError(f'cmd must be one of {sorted(COMMANDS)}')
    cmd = doc['cmd']
    if cmd == 'close':
        closed = frozenset(map(str, doc.get('lanes', ())))
        if lanes is not None and closed - lanes:
            raise ValueError(f'unknown lanes {sorted(closed - lanes)}')
        return MissionCommand(cmd, lanes=closed)
    if cmd == 'change':
        if doc.get('side') not in ('left', 'right'):
            raise ValueError('change needs "side": "left" or "right"')
        return MissionCommand(cmd, side=doc['side'])
    if cmd != 'start':
        return MissionCommand(cmd)
    if 'scenario' in doc:
        sc = SCENARIOS.get(str(doc['scenario']))
        if sc is None:
            raise ValueError(f'unknown scenario {doc["scenario"]}')
        return MissionCommand(cmd, sc.stops, name=sc.key)
    raw = doc.get('stops')
    if not isinstance(raw, list) or len(raw) < 2:
        raise ValueError('start needs a scenario or at least two stops')
    stops = []
    for item in raw:
        if not (isinstance(item, list | tuple) and len(item) == 2):
            raise ValueError(f'bad stop {item!r}; use [lane id, metres]')
        lane, s = str(item[0]), float(item[1])
        if lanes is not None and lane not in lanes:
            raise ValueError(f'unknown lane {lane}')
        if s < 0:
            raise ValueError(f'negative distance in {item!r}')
        stops.append((lane, s))
    return MissionCommand(cmd, tuple(stops), name=str(doc.get('name', 'custom')))
