"""Waiting stands: where an idle vehicle parks between rides.

Rebalancing in the AMoD sense, by rule: instead of sending every idle vehicle
back to the depot, spread them over stands so that the slowest pickup from any
ride stop is as fast as possible (coverage). One vehicle per stand.

Pure functions; `application/stands.py` supplies the times and who is where.
"""

from __future__ import annotations

from collections.abc import Collection, Mapping

# Coverage times closer than this count as equal; the nearer stand then wins.
SAME_COVER_S = 1.0


def worst_wait(
    parked: Collection[str],
    stops: Collection[str],
    eta_s: Mapping[tuple[str, str], float | None],
) -> float:
    """The slowest pickup (s) over all ride stops, from the nearest parked place.

    A stop no parked vehicle can reach counts as infinitely far.
    """
    worst = 0.0
    for stop in stops:
        times = [t for p in parked if (t := eta_s.get((p, stop))) is not None]
        worst = max(worst, min(times, default=float('inf')))
    return worst


def choose(
    free: Collection[str],
    parked: Collection[str],
    stops: Collection[str],
    eta_s: Mapping[tuple[str, str], float | None],
    drive_s: Mapping[str, float | None],
) -> str | None:
    """The free stand that covers the ride stops best, or None if none fits.

    `parked`: places the other idle vehicles hold (stands, the depot).
    `eta_s`: seconds from a parked place to a ride stop.
    `drive_s`: seconds for this vehicle to reach each free stand (None: no way).
    Order: best coverage, then the shortest drive, then the stand id.
    """
    best: tuple[float, float, str] | None = None
    for stand in sorted(free):
        drive = drive_s.get(stand)
        if drive is None:
            continue
        cover = worst_wait([*parked, stand], stops, eta_s)
        key = (round(cover / SAME_COVER_S), drive, stand)
        if best is None or key < best:
            best = key
    return best[2] if best else None
