"""Stage 5: the memory snapshot (simulation) and the PostgreSQL one agree."""

from fms_world import build_world

from amo_main_control.adapters.db.snapshot import PgOperations
from amo_main_control.application.snapshot import MemoryOperations
from amo_main_control.domain.enums import StopReason


def busy_world(store=None):
    """One car on a ride and stopped, one taken out of dispatch, one never seen."""
    fms, link, clock, car1, car2 = build_world(store)
    fms.rides.request_ride(1, 'k1', 'S1', 'S2')
    link.pump()
    link.emergency_stop(car1.vehicle_id, StopReason.OBSTACLE)
    fms.operator.set_dispatch(car2.vehicle_id, False, 7)
    fms.add_vehicle('PINKY-03')
    clock.advance(1)
    link.publish_status()
    return fms


def without_ids(rows):
    return [row | {'id': 0} for row in rows]


def test_both_readers_show_the_same_fleet(database, open_store) -> None:
    memory = MemoryOperations(busy_world().store)()
    busy_world(open_store())
    with PgOperations(database) as read:
        stored = read()
    for key in ('vehicles', 'requests', 'commands'):  # Ids come from the store.
        assert without_ids(memory[key]) == without_ids(stored[key]), key
    reasons = {v['vehicleNo']: v['unavailableReason'] for v in stored['vehicles']}
    assert reasons == {
        'PINKY-01': 'PAUSED',  # Emergency stop: waits for the operator.
        'PINKY-02': 'DISPATCH_DISABLED',
        'PINKY-03': 'NOT_REGISTERED',
    }
