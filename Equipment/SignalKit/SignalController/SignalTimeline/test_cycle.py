"""Exercise the cycle without starting ROS, opening sockets or sleeping."""

import os
from unittest import TestCase
from unittest.mock import patch

import run_signal_cycle as cycle


class CycleTests(TestCase):
    def test_wrap_and_shutdown(self):
        colors = cycle.ALL_RED.copy()
        phases = []

        def api(path, data=None):
            if path == 'light':
                head = data['head']
                colors[head] = data['command']
            state = {
                head: dict(
                    head=head, online=True, color=color, mode='ARMED_HIGH', result='OK'
                )
                for head, color in colors.items()
            }
            return state if path == 'lights' else state[data['head']]

        def dwell(active, color, seconds):
            cycle.verify({h: color if h == active else 'RED' for h in cycle.HEADS})
            phases.append((active, color, seconds))
            if len(phases) == 11:
                cycle.stop(None, None)

        with (
            patch.dict(os.environ, AMODE_SIGNAL_CYCLE_TOKEN='fixture'),
            patch.object(cycle.signal, 'signal'),
            patch.object(cycle, 'stopping', False),
            patch.object(cycle, 'api', api),
            patch.object(cycle, 'dwell', dwell),
        ):
            cycle.main()
        red = (None, 'RED', 2)
        expected = [red]
        for head in 'ABC':
            expected.extend([(head, 'GREEN', 10), (head, 'YELLOW', 3), red])
        self.assertEqual(phases, [*expected, ('A', 'GREEN', 10)])
        self.assertEqual(colors, cycle.ALL_RED)

    def test_unavailable_peer_stops_progress(self):
        lamps = {h: dict(online=True, mode='ARMED_HIGH', color='RED') for h in 'ABC'}
        lamps['C'] = {'online': False}
        with (
            patch.object(cycle, 'api', return_value=lamps),
            self.assertRaises(RuntimeError),
        ):
            cycle.verify(cycle.ALL_RED)

    def test_manual_server_cannot_start_cycle(self):
        with patch.object(cycle.urllib.request, 'urlopen') as connection:
            connection.return_value.__enter__.return_value.read.return_value = b'{}'
            with self.assertRaisesRegex(RuntimeError, 'manual mode'):
                cycle.api('lights')
