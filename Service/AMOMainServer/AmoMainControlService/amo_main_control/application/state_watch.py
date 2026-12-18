"""Watch the vehicle's own state in its periodic status.

FMS 동작 명세: if the vehicle's state and the FMS state differ for a while, leave
a warning event and keep the vehicle out of dispatch until an operator
approves it. The FMS never overwrites its state from a status sample; only
STATE_CHANGED events and registration change it.
"""

from __future__ import annotations

from amo_main_control.application.context import FmsContext
from amo_main_control.application.records import Vehicle
from amo_main_control.domain.enums import VehicleState


def watch_mismatch(ctx: FmsContext, vehicle: Vehicle, reported: VehicleState) -> None:
    """Warn (never fix) when the vehicle's own state and ours disagree."""
    now = ctx.now()
    vehicle.reported_state = reported
    if reported is vehicle.state:
        vehicle.state_mismatch_since = None
        return
    since = vehicle.state_mismatch_since or now
    vehicle.state_mismatch_since = since
    if (now - since).total_seconds() >= ctx.settings.state_mismatch_s:
        # Out of dispatch until an operator has looked (a rebooted or confused
        # vehicle would refuse the next passenger).
        vehicle.awaiting_restart = True
        ctx.event(
            'STATE_MISMATCH',
            f'mismatch-{vehicle.id}-{since.isoformat()}',
            vehicle_id=vehicle.id,
            details={'fms': vehicle.state, 'vehicle': reported},
        )
