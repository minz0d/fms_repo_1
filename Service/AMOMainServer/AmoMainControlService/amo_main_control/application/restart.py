"""What a restart approval settles before the vehicle may move again.

Without this a vehicle could stay stuck after the operator approved it
(found in review 3 and noted in the Stage 4 PR):
1. Its own state disagreed with the FMS state: approval cleared the hold, the
   mismatch was seen again 5 s later and the vehicle was held again, forever.
   Now the approval adopts the vehicle's own state. The operator has looked at
   the vehicle, so its report wins; nothing else ever overwrites the FMS state
   from a status sample.
2. It rebooted during a ride and came back in CHARGING. An unboarded ride stayed
   assigned to a vehicle that could not drive to the pickup: now it goes back
   to the queue. With a passenger on board the vehicle drives on to the
   destination (proposed transitions 27 and 28, motion.py).
Call `settle()` inside the approval transaction, before the hold is cleared.
"""

from __future__ import annotations

from amo_main_control.application import motion
from amo_main_control.application.context import FmsContext
from amo_main_control.application.dispatch_service import DispatchService
from amo_main_control.application.records import Vehicle
from amo_main_control.domain.enums import RequestStatus


def settle(ctx: FmsContext, dispatch: DispatchService, vehicle: Vehicle) -> None:
    _adopt_reported_state(ctx, vehicle)
    store = ctx.store
    current = store.open_dispatch_of_vehicle(vehicle.id)
    if current is None:
        return
    request = store.requests[current.request_id]
    if (
        request.status is RequestStatus.ASSIGNED
        and vehicle.state not in motion.CAN_SERVE_PICKUP
    ):
        dispatch.release(current, 'RESTART_STATE')


def _adopt_reported_state(ctx: FmsContext, vehicle: Vehicle) -> None:
    reported, before = vehicle.reported_state, vehicle.state
    since = vehicle.state_mismatch_since
    # Only a lasting mismatch (STATE_MISMATCH): one sample may lag a STATE_CHANGED.
    if since is None or reported in (None, before):
        return
    if (ctx.now() - since).total_seconds() < ctx.settings.state_mismatch_s:
        return
    vehicle.state, vehicle.state_mismatch_since = reported, None
    ctx.event(
        'STATE_ADOPTED',
        f'adopt-{vehicle.id}-{vehicle.epoch}-{ctx.now().isoformat()}',
        vehicle_id=vehicle.id,
        details={'fms': before, 'vehicle': reported},
        state_scope='VEHICLE',  # The stored vehicle state (adapters/db).
        state_from=before,
        state_to=reported,
        epoch=vehicle.epoch,
    )
