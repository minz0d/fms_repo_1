"""Review 3: what a restart approval settles is kept after a server restart."""

from fms_world import build_world, start_fms

from amo_main_control.domain.enums import VehicleState


def test_adopted_state_and_released_hold_survive_a_restart(open_store) -> None:
    stores = [open_store()]
    fms, link, clock, car1, _ = build_world(stores[0])
    car1.state = VehicleState.CHARGING
    for _ in range(6):
        clock.advance(1)
        link.publish_status()
    fms.links.approve_restart(car1.vehicle_id)

    stores.pop().close()
    fms = start_fms(link, clock, open_store())
    vehicle = fms.store.vehicles[car1.vehicle_id]
    assert vehicle.state is VehicleState.CHARGING
    assert vehicle.reported_state is VehicleState.CHARGING
    assert not vehicle.awaiting_restart and vehicle.state_mismatch_since is None
