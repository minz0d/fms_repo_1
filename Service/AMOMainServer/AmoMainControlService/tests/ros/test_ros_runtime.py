"""Runtime choices for the ROS 2 link (no ROS needed for these)."""

import importlib.util
from contextlib import ExitStack

import pytest

from amo_main_control.config import Settings, _domains
from amo_main_control.runtime import ConfigError, build


def test_ros_and_simulation_together_are_refused() -> None:
    settings = Settings(simulation=True, ros_domains=(30,), dev_password='pw')
    with ExitStack() as stack, pytest.raises(ConfigError, match='together'):
        build(settings, stack)


@pytest.mark.skipif(
    importlib.util.find_spec('rclpy') is not None, reason='ROS 2 is installed here'
)
def test_ros_without_rclpy_says_what_is_missing() -> None:
    settings = Settings(ros_domains=(30, 31), dev_password='pw')
    with ExitStack() as stack, pytest.raises(ConfigError, match='ROS 2'):
        build(settings, stack)


def test_domain_list_is_parsed_and_checked() -> None:
    assert _domains('30, 31,32,33') == (30, 31, 32, 33)
    assert _domains('') == ()
    with pytest.raises(ValueError):
        _domains('30,300')
