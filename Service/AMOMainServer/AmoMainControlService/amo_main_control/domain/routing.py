"""Rules for routing a fleet on one lane graph: who blocks whom.

Main Control plans each drive on the shared map and sends the route with the
MOVE_TO. Lanes another vehicle stands on are closed for the plan, so two
vehicles are not sent through the same lane or junction leg at once; when a
lane ahead on a delivered route becomes occupied, the route is planned again
and sent as APPLY_ROUTE. The vehicle's own lane is never closed (it has to
leave it), and a plan that fails with closures falls back to the plain route,
so routing never makes a reachable target unreachable.
"""

from __future__ import annotations

from collections.abc import Iterable, Mapping


def occupied_by_others(
    lanes_of: Mapping[int, str | None], vehicle_id: int
) -> frozenset[str]:
    """Lanes the other vehicles stand on; off-graph vehicles (in a bay) hold none."""
    return frozenset(
        lane for vid, lane in lanes_of.items() if vid != vehicle_id and lane is not None
    )


def lanes_ahead(route_lanes: Iterable[str], current: str | None) -> list[str]:
    """The route's lanes after the vehicle's current one (all, if it is on none)."""
    lanes = list(route_lanes)
    if current is None or current not in lanes:
        return lanes
    return lanes[lanes.index(current) + 1 :]


def blocked_lane(
    route_lanes: Iterable[str], current: str | None, occupied: frozenset[str]
) -> str | None:
    """The first lane ahead on the route that another vehicle occupies, if any."""
    for lane in lanes_ahead(route_lanes, current):
        if lane in occupied:
            return lane
    return None
