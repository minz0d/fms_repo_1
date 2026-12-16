"""Keep the existing G3 planner on the perimeter for a single continuous leg."""
from copy import copy
from dataclasses import replace
import importlib.util
from pathlib import Path
import sys

_spec = importlib.util.spec_from_file_location(
    'g3_full_plan', Path(__file__).resolve().parents[1]/'g3_plan.py')
_base = importlib.util.module_from_spec(_spec)
sys.modules[_spec.name] = _base
_spec.loader.exec_module(_base)
YIELDS, bar_offset, check_stop = _base.YIELDS, _base.bar_offset, _base.check_stop


def plan(graph, start, goal, *, retry_left=False):
    # Snap on the full graph before filtering. Never move a click on an
    # internal road to a nearby loop segment to make the route possible.
    for pose, is_start in ((start, True), (goal, False)):
        lane, _ = _base._project(graph, pose, start=is_start)
        if not graph.lanes[lane].road.startswith('loop_'):
            raise ValueError('outer loop only: select a perimeter lane')
    loop = copy(graph)
    loop.lanes = {
        key: replace(lane, left=None, right=None,
                     successors=tuple(s for s in lane.successors
                                      if graph.lanes[s].road.startswith('loop_')))
        for key, lane in graph.lanes.items()
    }
    trip = _base.plan(loop, start, goal)
    if not trip.sections or any(s.kind != 'road' or not loop.lanes[s.lane].road.startswith('loop_')
                                for s in trip.sections):
        raise ValueError('route leaves the outer loop')
    return trip
