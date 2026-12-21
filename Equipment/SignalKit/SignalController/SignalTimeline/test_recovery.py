"""Check reconnection policy without ROS or device traffic."""

from threading import Lock
from unittest import TestCase

from recovery import RecoverRed


class Channel:
    def __init__(self):
        self.calls = []
        self.fail_red = False
        self.state = dict(
            online=True, color='OFF', mode='DISARMED', command='AGENT_LOST'
        )

    def snapshot(self):
        return self.state.copy()

    def send(self, command):
        self.calls.append(command)
        if command == 'ARM HIGH':
            self.state.update(mode='ARMED_HIGH', command='ARM_HIGH', color='OFF')
        elif command == 'RED':
            if self.fail_red:
                return 504, {}
            self.state.update(color='RED', command='RED')
        return 200, self.snapshot()


class TestRecovery(TestCase):
    def setUp(self):
        self.lamps = {name: Channel() for name in 'ABC'}
        self.client = RecoverRed(self.lamps, Lock(), 'AB')

    def tick(self):
        for name in self.client.enabled:
            self.client.check(name)

    def test_reconnect_only_once(self):
        self.tick()
        self.tick()
        for name in 'AB':
            self.assertEqual(self.lamps[name].calls, ['ARM HIGH', 'RED'])
        self.assertFalse(self.lamps['C'].calls)

    def test_respect_off_and_disarm(self):
        self.client.command('A', 'OFF')
        self.client.command('B', 'DISARM')
        self.tick()
        self.assertFalse(self.lamps['A'].calls or self.lamps['B'].calls)

    def test_do_not_override_color_or_replay_green(self):
        self.client.command('A', 'GREEN')
        self.lamps['A'].state.update(mode='ARMED_HIGH', command='GREEN', color='GREEN')
        self.tick()
        self.assertFalse(self.lamps['A'].calls)
        self.lamps['A'].state.update(mode='DISARMED', command='AGENT_LOST', color='OFF')
        self.tick()
        self.assertEqual(self.lamps['A'].calls, ['ARM HIGH', 'RED'])

    def test_stale_and_retry(self):
        self.lamps['A'].state.update(online=False)
        self.lamps['B'].fail_red = True
        self.tick()
        self.lamps['B'].fail_red = False
        self.tick()
        self.assertFalse(self.lamps['A'].calls)
        self.assertEqual(self.lamps['B'].calls, ['ARM HIGH', 'RED', 'RED'])
