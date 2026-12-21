"""Main Control as signal master: the phase reaches every vehicle domain."""

import json
import threading

from amo_main_control.adapters.mock.signals import MockSignalController, SignalPlan
from amo_main_control.adapters.mock.simulator import HEADS
from amo_main_control.adapters.ros.bus import MemoryBus
from amo_main_control.adapters.ros.signal_feed import TOPIC, SignalFeed
from amo_main_control.config import Settings


def feed_for(buses, plan=None):
    return SignalFeed(buses, MockSignalController(HEADS, plan=plan), lambda: None)


def sent(bus):
    return [json.loads(msg.data) for name, msg in bus.published if name == TOPIC]


def test_every_domain_gets_the_same_heads_from_the_map():
    buses = [MemoryBus(d) for d in (30, 31, 32, 33)]
    feed = feed_for(buses)
    feed.step(0.2)
    docs = [sent(b)[-1] for b in buses]
    assert all(d == docs[0] for d in docs)
    assert set(docs[0]['heads']) == {'TL-W', 'TL-N', 'TL-E'}
    assert docs[0]['source'] == 'main_control' and docs[0]['phase'] == 'NORTH_GREEN'


def test_the_heads_follow_the_plan_through_the_cycle():
    bus = MemoryBus(32)
    feed = feed_for(
        [bus],
        SignalPlan(
            north_green_ms=1000, east_green_ms=1000, yellow_ms=500, all_red_ms=500
        ),
    )
    phases = []
    for _ in range(25):
        feed.step(0.2)
        phases.append(sent(bus)[-1]['phase'])
    assert phases[0] == 'NORTH_GREEN'
    for name in ('NORTH_YELLOW', 'ALL_RED', 'EAST_GREEN', 'EAST_YELLOW'):
        assert name in phases
    all_red = next(d for d in sent(bus) if d['phase'] == 'ALL_RED')
    assert set(all_red['heads'].values()) == {'RED'}


def test_run_publishes_until_stopped():
    bus = MemoryBus(30)
    feed = SignalFeed([bus], MockSignalController(HEADS), lambda: None, period_s=0.01)
    stop = threading.Event()
    worker = threading.Thread(target=feed.run, args=(stop,))
    worker.start()
    threading.Event().wait(0.1)
    stop.set()
    worker.join(1)
    assert len(sent(bus)) >= 3


def test_signal_master_setting(monkeypatch):
    assert Settings().signal_master is True
    monkeypatch.setenv('AMO_SIGNAL_MASTER', '0')
    assert Settings.from_env().signal_master is False
