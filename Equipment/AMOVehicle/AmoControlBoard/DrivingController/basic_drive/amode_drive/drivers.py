"""The driver for a mission: the map brain, or lane keeping without a map."""

from __future__ import annotations

from amode_drive.brain import Brain, BrainConfig
from amode_drive.junction import JunctionConfig
from amode_drive.lanekeep import KeepConfig, LaneKeeper
from amode_drive.plan import DriveMap
from amode_drive.scenarios import SCENARIOS
from amode_drive.shift import ShiftConfig
from amode_drive.testroads import prepare


def make_driver(name: str, stops: list, full: DriveMap, doc: dict, gate: str):
    """(driver, its map, its stops) for a scenario name or custom stops.

    'vision' scenarios get a LaneKeeper (no map, the full map is kept for the
    caller); test roads get their own cut map; everything else the full map.
    """
    sc = SCENARIOS.get(name)
    if sc is not None and sc.road.startswith('vision'):
        return keeper_for(sc, gate), full, stops
    dmap = full
    if sc is not None and sc.road:
        dmap, stops, _ = prepare(sc, doc)
    return Brain(dmap, BrainConfig(gate_mode=gate)), dmap, stops


def keeper_for(sc, gate: str) -> LaneKeeper:
    """Lane keeping for a 'vision' scenario; gate: auto, signal or stop_and_go."""
    junction = JunctionConfig(turn=sc.turn, head=sc.head, gate=gate)
    keep = KeepConfig(stop_at_line=sc.stop_line)
    shift = ShiftConfig(room=sc.room)
    return LaneKeeper(sc.distance, keep, junction, shift, sc.changes)
