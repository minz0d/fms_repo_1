"""Stage 5: the FMS TCP port (interfaces/tcp) over real loopback sockets."""

import asyncio

import pytest
from staff import EMAIL, PASSWORD, staff_app
from tcp_client import exchange, frame, legacy_request

from amo_main_control.adapters.tcp.frame import MAX_FRAME_BYTES
from amo_main_control.adapters.tcp.gateway import FMS_ROUTES, TcpGateway, routes


def run(test, timeout_s: float = 10.0):
    """Start a gateway on a free port, run `test(port)`, stop the gateway."""
    app, _ = staff_app(lambda: {'vehicles': []})

    async def main():
        gateway = TcpGateway(
            app, routes(FMS_ROUTES), '127.0.0.1', 0, timeout_s=timeout_s
        )
        await gateway.start()
        try:
            return await test(gateway.port)
        finally:
            await gateway.close()

    return asyncio.run(main())


async def token(port: int) -> str:
    login = legacy_request('POST', '/api/auth/login', body={
        'email': EMAIL, 'password': PASSWORD,
    })  # fmt: skip
    status, body = await exchange(port, [login])
    assert status == 200
    return body['token']


def test_legacy_client_signs_in_and_reads_the_snapshot() -> None:
    async def test(port):
        request = legacy_request('GET', '/api/operations', await token(port))
        return await exchange(port, [request])

    assert run(test) == (200, {'vehicles': []})


def test_frame_split_into_single_bytes_is_put_back_together() -> None:
    async def test(port):
        request = legacy_request('GET', '/api/operations', await token(port))
        pieces = [request[i : i + 1] for i in range(len(request))]
        return await exchange(port, pieces[:6] + [b''.join(pieces[6:])], 0.01)

    assert run(test) == (200, {'vehicles': []})


def test_back_to_back_frames_get_one_answer() -> None:
    """One request per connection: the second frame is not answered."""

    async def test(port):
        one = legacy_request('GET', '/api/operations', await token(port))
        return await exchange(port, [one + one])

    assert run(test) == (200, {'vehicles': []})


def test_oversized_frame_is_refused_before_its_body() -> None:
    header = (MAX_FRAME_BYTES + 1).to_bytes(4, 'big')
    assert run(lambda port: exchange(port, [header])) == (
        413, {'detail': 'FRAME_TOO_LARGE'},
    )  # fmt: skip


@pytest.mark.parametrize(
    ('payload', 'code'),
    [
        (b'', 'EMPTY_FRAME'),
        (b'not json', 'INVALID_JSON'),
        (b'[1, 2]', 'INVALID_ENVELOPE'),
        (b'{"method": "PATCH", "path": "/api/operations"}', 'INVALID_ENVELOPE'),
        (b'{"method": "GET", "path": "api/operations"}', 'INVALID_PATH'),
        (b'{"method": "GET", "path": "/x", "body": "%%%"}', 'INVALID_BODY'),
        (b'{"method": "GET", "path": "/x", "headers": {"a": 1}}', 'INVALID_HEADERS'),
        (
            '{"method": "GET", "path": "/x", "headers": {"a": "관제"}}'.encode(),
            'INVALID_HEADERS',
        ),
        (
            b'{"method": "GET", "path": "/x", "headers": {"a": "b\\r\\nc: d"}}',
            'INVALID_HEADERS',
        ),
    ],
)
def test_malformed_requests_get_400(payload, code) -> None:
    assert run(lambda port: exchange(port, [frame(payload)])) == (
        400, {'detail': code},
    )  # fmt: skip


@pytest.mark.parametrize(
    ('method', 'path'),
    [
        ('GET', '/api/health'),  # The app has it, but not on this port.
        ('GET', '/docs'),
        ('DELETE', '/api/operations'),
        ('POST', '/api/vehicles/1/self-destruct'),
        ('POST', '/api/vehicles/x/stop'),
    ],
)
def test_paths_not_on_this_port_are_404(method, path) -> None:
    request = legacy_request(method, path)
    assert run(lambda port: exchange(port, [request])) == (
        404, {'detail': 'NOT_FOUND'},
    )  # fmt: skip


def test_missing_or_wrong_token_is_401() -> None:
    async def test(port):
        return [
            await exchange(port, [legacy_request('GET', '/api/operations', t)])
            for t in ('', 'wrong')
        ]

    assert run(test) == [(401, {'detail': 'UNAUTHORIZED'})] * 2


def test_commands_without_a_vehicle_link_are_503() -> None:
    async def test(port):
        request = legacy_request('POST', '/api/vehicles/1/stop', await token(port))
        return await exchange(port, [request])

    assert run(test) == (503, {'detail': 'VEHICLE_LINK_NOT_READY'})


def test_a_stalled_client_is_cut_off() -> None:
    async def test(port):
        return await exchange(port, [b'\x00\x00\x01\x00{"me'])  # Never finishes.

    assert run(test, timeout_s=0.3) is None
