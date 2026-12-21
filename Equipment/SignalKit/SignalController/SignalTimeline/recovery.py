"""Fail to red after a confirmed firmware reconnect. Never restore a release."""

from http import HTTPStatus
from threading import Event, Thread
from time import strftime


class RecoverRed:
    def __init__(self, channels, lock, heads):
        self.channels = channels
        self.lock = lock
        self.enabled = {head: True for head in heads}
        self.pending = set()
        self.stop = Event()
        self.thread = Thread(target=self.run, daemon=True, name='recover-red')

    def command(self, head, command):
        # Called under the bridge lock. An operator shutdown cancels even a pending retry.
        if head not in self.enabled:
            return
        self.pending.discard(head)
        if command in ('OFF', 'DISARM'):
            self.enabled[head] = False
        elif command in ('RED', 'GREEN', 'YELLOW'):
            self.enabled[head] = True

    def check(self, head):
        channel = self.channels[head]
        with self.lock:
            if not self.enabled[head]:
                return
            state = channel.snapshot()
            if not state['online']:
                return
            if state.get('command') in ('DISARM', 'OFF'):
                self.command(head, state['command'])
                return
            if state.get('color') != 'OFF':
                self.pending.discard(head)
                return
            if state.get('mode') == 'DISARMED' and state.get('command') in (
                'AGENT_LOST',
                'STARTUP',
            ):
                self.pending.add(head)
                code, state = channel.send('ARM HIGH')
                if code != HTTPStatus.OK:
                    return
            if (
                head not in self.pending
                or state.get('mode') != 'ARMED_HIGH'
                or state.get('command') != 'ARM_HIGH'
                or state.get('color') != 'OFF'
            ):
                return
            code, answer = channel.send('RED')
            if code == HTTPStatus.OK and answer.get('color') == 'RED':
                self.pending.discard(head)
                print(
                    strftime('%H:%M:%S'),
                    head,
                    'reconnected, red acknowledged',
                    flush=True,
                )

    def run(self):
        while not self.stop.wait(0.12):
            for head in self.enabled:
                if self.stop.is_set():
                    return
                try:
                    self.check(head)
                except Exception as exc:
                    print(
                        strftime('%H:%M:%S'),
                        head,
                        'recovery error',
                        str(exc),
                        flush=True,
                    )
                    self.stop.wait(0.5)

    def close(self):
        self.stop.set()
        if self.thread.is_alive():
            self.thread.join()
