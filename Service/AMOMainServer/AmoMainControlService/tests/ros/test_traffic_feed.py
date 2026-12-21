"""Traffic feed: each robot domain hears where the robots of the other domains are."""

import json
from types import SimpleNamespace

from amo_main_control.adapters.ros.bus import MemoryBus
from amo_main_control.adapters.ros.traffic_feed import TOPIC, TrafficFeed


class Link:
    def __init__(self):
        self.positions, self.domains = {}, {}

    def domain_of(self, vid):
        return self.domains.get(vid)

    def heard(self, vid, domain, x, t, state='TO_PICKUP'):
        self.domains[vid] = domain
        report = SimpleNamespace(
            x_m=x,
            y_m=0.14,
            yaw_rad=3.14,
            speed_mps=0.05,
            state=SimpleNamespace(value=state),
        )
        self.positions[vid] = (report, t)


def last(bus):
    return [json.loads(m.data) for name, m in bus.published if name == TOPIC][-1]


def test_each_domain_hears_the_others_but_not_itself():
    link, clock = Link(), [100.0]
    buses = [MemoryBus(d) for d in (31, 32, 33)]
    link.heard(1, 31, 1.0, 99.8)
    link.heard(2, 32, 1.4, 99.6)
    TrafficFeed(link, buses, lambda: clock[0]).step()
    assert [v['id'] for v in last(buses[0])['vehicles']] == [2]
    assert [v['id'] for v in last(buses[1])['vehicles']] == [1]
    third = last(buses[2])['vehicles']
    assert [v['id'] for v in third] == [1, 2] and third[1]['age_ms'] == 400
    assert third[0]['x'] == 1.0 and third[0]['state'] == 'TO_PICKUP'


def test_old_reports_are_left_out():
    link, bus = Link(), MemoryBus(31)
    link.heard(2, 32, 1.4, 90.0)
    TrafficFeed(link, [bus], lambda: 100.0).step()
    assert last(bus) == {'vehicles': [], 'source': 'main_control'}
