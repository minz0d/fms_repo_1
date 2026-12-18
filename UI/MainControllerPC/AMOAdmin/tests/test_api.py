"""The session against a stand-in server: sign-in, polling, commands, expiry."""

from samples import SNAPSHOT

from amo_admin.api import FmsApi
from amo_admin.net.client import Server

ACCOUNT = {'id': 1, 'name': 'Ops', 'role': 'OPERATOR'}


def signed_in(qtbot, server) -> FmsApi:
    server.routes['POST', '/api/auth/login'] = (
        200, {'token': 'tok', 'expiresAt': 'x', 'account': ACCOUNT},
    )  # fmt: skip
    server.routes['GET', '/api/operations'] = (200, SNAPSHOT)
    api = FmsApi()
    with qtbot.waitSignal(api.snapshot, timeout=5000) as got:
        with qtbot.waitSignal(api.signed_in, timeout=5000):
            api.sign_in(Server('127.0.0.1', server.port), 'ops@amo.test', 'pw')
    assert got.args[0].vehicles[0].number == 'PINKY-01'
    return api


def test_sign_in_then_the_snapshot_arrives(qtbot, server) -> None:
    api = signed_in(qtbot, server)
    login = server.requests[0]
    assert login['json'] == {'email': 'ops@amo.test', 'password': 'pw'}
    assert server.token_of() == 'Bearer tok'
    assert api.account == ACCOUNT
    api.sign_out()


def test_wrong_password_shows_the_server_code(qtbot, server) -> None:
    server.routes['POST', '/api/auth/login'] = (401, {'detail': 'UNAUTHORIZED'})
    api = FmsApi()
    with qtbot.waitSignal(api.sign_in_failed, timeout=5000) as failed:
        api.sign_in(Server('127.0.0.1', server.port), 'a@b.c', 'bad')
    assert failed.args == ['UNAUTHORIZED'] and not api.token


def test_no_server_is_reported(qtbot) -> None:
    api = FmsApi()
    with qtbot.waitSignal(api.sign_in_failed, timeout=15000) as failed:
        api.sign_in(Server('127.0.0.1', 1), 'a@b.c', 'pw')
    assert failed.args == ['NO_ANSWER']


def test_command_refusal_carries_the_reason(qtbot, server) -> None:
    api = signed_in(qtbot, server)
    server.routes['POST', '/api/vehicles/2/recall'] = (
        409, {'detail': 'PASSENGER_ON_BOARD'},
    )  # fmt: skip
    with qtbot.waitSignal(api.command_done, timeout=5000) as done:
        api.command('recall', 2)
    assert done.args == ['recall', 2, 409, 'PASSENGER_ON_BOARD']
    server.routes['PUT', '/api/vehicles/3/dispatch-enabled'] = (
        200, {'dispatchEnabled': True},
    )  # fmt: skip
    with qtbot.waitSignal(api.command_done, timeout=5000) as done:
        api.command('dispatch-enabled', 3, enabled=True)
    assert done.args == ['dispatch-enabled', 3, 200, '']
    sent = next(r for r in server.requests if r['method'] == 'PUT')
    assert sent['json'] == {'enabled': True}
    api.sign_out()


def test_expired_session_signs_out(qtbot, server) -> None:
    api = signed_in(qtbot, server)
    server.routes['GET', '/api/operations'] = (401, {'detail': 'UNAUTHORIZED'})
    with qtbot.waitSignal(api.signed_out, timeout=5000) as out:
        api.refresh()
    assert out.args == ['EXPIRED'] and not api.token


def test_server_gone_marks_the_link_down(qtbot, server) -> None:
    api = signed_in(qtbot, server)
    server.stop()
    with qtbot.waitSignal(api.link, timeout=15000, check_params_cb=lambda ok: not ok):
        api.refresh()
    api.sign_out()
