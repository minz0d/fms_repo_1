"""The same link over real rclpy: runs only where ROS 2 Jazzy and amo_msgs exist.

    source /opt/ros/jazzy/setup.bash && source <ws>/install/setup.bash
    uv run pytest tests/ros/test_rclpy_link.py   (or plain pytest in that shell)

Uses ROS domain 77 so it does not meet the Pinkies (30-33) or signals (16).
"""

import importlib.util
import time

import pytest
from fms_world import PLACES, Clock

needs_ros = pytest.mark.skipif(
    importlib.util.find_spec('rclpy') is None
    or importlib.util.find_spec('amo_msgs') is None,
    reason='ROS 2 Jazzy with amo_msgs is not installed here',
)


def _until(check, timeout_s: float = 5.0) -> bool:
    end = time.monotonic() + timeout_s
    while time.monotonic() < end:
        if check():
            return True
        time.sleep(0.05)
    return False


@needs_ros
def test_register_stop_resume_and_status_over_rclpy() -> None:
    from amo_main_control.adapters.mock.routes import StraightLineRoutes
    from amo_main_control.adapters.ros.fake_pinky import FakePinky
    from amo_main_control.adapters.ros.rclpy_bus import RclpyBus
    from amo_main_control.adapters.ros.vehicle_link import RosVehicleLink
    from amo_main_control.application.fms import Fms
    from amo_main_control.domain.enums import CommandStatus

    clock = Clock()
    server = RclpyBus(77, 'amo_main_control_test')
    client = RclpyBus(77, 'fake_pinky_test')
    link = RosVehicleLink([server], now=clock)
    try:
        fms = Fms(link, StraightLineRoutes(PLACES, speed_mps=0.1), clock)
        link.attach(fms.reports, fms.links)
        fms.add_vehicle('PINKY-01')
        link.start()
        car = FakePinky(client, 'PINKY-01', PLACES, 'S1', state='IDLE', now=clock)
        car.connect()
        vehicle = fms.store.vehicles[car.vehicle_id]
        assert _until(lambda: vehicle.battery.level.value != 'UNKNOWN')

        fms.operator.stop(car.vehicle_id, account_id=1)
        assert _until(lambda: vehicle.stopped)  # STOPPED event came back.
        assert car.halted
        fms.operator.resume(car.vehicle_id, account_id=1)
        assert _until(lambda: not vehicle.stopped)
        assert _until(
            lambda: all(
                c.status is CommandStatus.COMPLETED for c in fms.store.commands.values()
            )
        )
    finally:
        link.close()
        client.close()
