"""Main Control drives the ESP32 signal boards: interlock, arming, offline boards."""

from amo_main_control.adapters.mock.signals import MockSignalController, SignalPlan
from amo_main_control.adapters.mock.simulator import HEADS
from amo_main_control.adapters.ros.bus import MemoryBus
from amo_main_control.adapters.ros.signal_boards import BOARDS, SignalBoards
from amo_main_control.adapters.ros.signal_feed import SignalFeed, string_type
from amo_main_control.config import Settings

String = string_type()
PLAN = SignalPlan(
    north_green_ms=1000, east_green_ms=1000, yellow_ms=400, all_red_ms=400
)


class Clock:
    def __init__(self):
        self.t = 100.0

    def __call__(self):
        return self.t


class FakeBoard:
    """Firmware stand-in: answers commands like MicroRosSignal.ino."""

    def __init__(self, bus, ns, head, armed=True, color='RED'):
        self.bus, self.ns, self.head = bus, ns, head
        self.mode = 'ARMED_HIGH' if armed else 'DISARMED'
        self.color, self.alive, self.lag = color, True, False
        bus.subscribe(f'{ns}/cmd', String, None, self.command)

    def command(self, msg):
        if self.lag:
            return
        if msg.data == 'ARM HIGH':
            self.mode, self.color = 'ARMED_HIGH', 'OFF'
        elif msg.data in ('RED', 'YELLOW', 'GREEN') and self.mode != 'DISARMED':
            self.color = msg.data
        self.report()

    def report(self):
        if self.alive:
            text = f'color={self.color} mode={self.mode} command=X result=OK head={self.head}'
            self.bus.publisher(f'{self.ns}/state', String, None)(String(data=text))


def rig(**board_kw):
    bus, clock = MemoryBus(71), Clock()
    controller = MockSignalController(HEADS, plan=PLAN)
    boards = SignalBoards(bus, controller, clock=clock)
    fakes = {h: FakeBoard(bus, ns, h[-1], **board_kw) for h, ns in BOARDS.items()}
    return bus, clock, controller, boards, fakes


def tick(bus, clock, controller, boards, fakes, dt=0.2):
    clock.t += dt
    controller.step(dt)
    for fake in fakes.values():
        fake.report()
    bus.pump()
    boards.step()
    bus.pump()


def test_boards_follow_the_plan_and_never_show_crossing_greens():
    bus, clock, controller, boards, fakes = rig()
    seen = set()
    for _ in range(60):
        tick(bus, clock, controller, boards, fakes)
        colors = {h: f.color for h, f in fakes.items()}
        assert not (
            colors['TL-N'] in {'GREEN', 'YELLOW'}
            and {'GREEN', 'YELLOW'} & {colors['TL-W'], colors['TL-E']}
        )
        seen.add(tuple(sorted(colors.items())))
    assert (('TL-E', 'RED'), ('TL-N', 'GREEN'), ('TL-W', 'RED')) in seen
    assert (('TL-E', 'GREEN'), ('TL-N', 'RED'), ('TL-W', 'GREEN')) in seen


def test_a_disarmed_board_is_armed_first():
    bus, clock, controller, boards, fakes = rig(armed=False, color='OFF')
    for _ in range(6):
        tick(bus, clock, controller, boards, fakes)
    assert all(f.mode == 'ARMED_HIGH' for f in fakes.values())
    assert fakes['TL-N'].color in {'GREEN', 'YELLOW'}
    assert fakes['TL-W'].color == 'RED' and fakes['TL-E'].color == 'RED'


def test_green_waits_until_a_lagging_board_reports_red():
    bus, clock, controller, boards, fakes = rig()
    controller.plan = SignalPlan(
        north_green_ms=1000, east_green_ms=2000, yellow_ms=400, all_red_ms=400
    )
    for _ in range(3):
        tick(bus, clock, controller, boards, fakes)
    assert fakes['TL-N'].color == 'GREEN'
    fakes['TL-N'].lag = True  # stuck on green: east and west must stay red
    for _ in range(7):
        tick(bus, clock, controller, boards, fakes)
    assert controller.phase.startswith('EAST')
    assert fakes['TL-W'].color == 'RED' and fakes['TL-E'].color == 'RED'
    fakes['TL-N'].lag = False
    for _ in range(4):
        tick(bus, clock, controller, boards, fakes)
    assert fakes['TL-N'].color == 'RED' and fakes['TL-W'].color == 'GREEN'


def test_an_offline_board_gets_nothing_and_holds_back_greens():
    bus, clock, controller, boards, fakes = rig()
    fakes['TL-E'].alive = False
    for _ in range(20):
        tick(bus, clock, controller, boards, fakes)
    assert boards.status()['TL-E']['online'] is False
    assert not [m for n, m in bus.published if n == '/esp32_signal_demo/cmd']
    assert fakes['TL-N'].color != 'GREEN'  # TL-E is not confirmed red


def test_the_feed_steps_the_boards():
    bus, clock, controller, boards, fakes = rig()
    feed = SignalFeed([MemoryBus(32)], controller, lambda: None, boards=boards)
    for _ in range(3):
        clock.t += 0.2
        for fake in fakes.values():
            fake.report()
        bus.pump()
        feed.step(0.2)
        bus.pump()
    assert fakes['TL-N'].color == 'GREEN'


def test_board_setting(monkeypatch):
    assert Settings().signal_boards_domain is None
    monkeypatch.setenv('AMO_SIGNAL_BOARDS', '1')
    assert Settings.from_env().signal_boards_domain == 71
    monkeypatch.setenv('AMO_SIGNAL_BOARDS', '34')
    assert Settings.from_env().signal_boards_domain == 34
