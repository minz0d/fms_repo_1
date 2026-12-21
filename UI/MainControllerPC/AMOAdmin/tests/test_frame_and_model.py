"""The frame codec and the snapshot parser, without Qt."""

import json
from base64 import b64encode
from datetime import UTC, datetime

import pytest
from samples import SNAPSHOT

from amo_admin import model
from amo_admin.net.client import Server, exchange
from amo_admin.net.frame import (
    MAX_FRAME_BYTES,
    FrameError,
    decode_response,
    encode_request,
)


def response(status, body, raw=None) -> bytes:
    data = raw if raw is not None else json.dumps(body).encode()
    payload = json.dumps({'status': status, 'headers': {},
                          'body': b64encode(data).decode()}).encode()  # fmt: skip
    return len(payload).to_bytes(4, 'big') + payload


def test_request_frame_matches_the_contract() -> None:
    frame = encode_request('POST', '/api/auth/login', '', {'email': 'a@b.c'})
    size = int.from_bytes(frame[:4], 'big')
    envelope = json.loads(frame[4:])
    assert size == len(frame) - 4
    assert envelope['method'] == 'POST' and envelope['path'] == '/api/auth/login'
    assert envelope['headers']['Content-Type'] == ['application/json']
    assert 'Authorization' not in envelope['headers']
    token = json.loads(encode_request('GET', '/x', 'abc')[4:])['headers']
    assert token['Authorization'] == ['Bearer abc']
    with pytest.raises(ValueError):
        encode_request('GET', '/x', 'a b')


def test_response_frames_are_checked() -> None:
    assert decode_response(response(200, {'ok': 1})) == (200, {'ok': 1})
    assert decode_response(response(204, None, raw=b'')) == (204, None)
    bad = [
        b'\x00\x00\x00\x05abc',  # Shorter than it says.
        (MAX_FRAME_BYTES + 1).to_bytes(4, 'big'),
        response(200, None, raw=b'not json'),
        response(42, {}),
    ]
    for frame in bad:
        with pytest.raises(FrameError):
            decode_response(frame)


def test_exchange_with_a_server(server) -> None:
    server.routes['GET', '/api/operations'] = (200, {'vehicles': []})
    status, body = exchange(Server('127.0.0.1', server.port), 'GET',
                            '/api/operations', 'tok')  # fmt: skip
    assert (status, body) == (200, {'vehicles': []})
    assert server.token_of() == 'Bearer tok'


def test_no_server_is_an_os_error() -> None:
    with pytest.raises(OSError):
        exchange(Server('127.0.0.1', 1), 'GET', '/api/operations', timeout_s=1)


def test_snapshot_is_parsed_and_unknown_parts_are_tolerated() -> None:
    snap = model.parse(SNAPSHOT)
    v1, v2, v3, v4 = snap.vehicles
    assert (v1.number, v1.battery_percent, v1.needs_attention) == (
        'PINKY-01',
        87.5,
        False,
    )
    assert v2.stopped and v2.needs_operator and v2.needs_attention
    assert v3.connection == 'DISCONNECTED' and not v3.dispatch_enabled
    assert v4.x_m is None and v4.last_report_at is None
    now = datetime(2026, 12, 8, 9, 0, 5, tzinfo=UTC)
    assert v1.age_s(now) == 5.0 and v3.age_s(now) == 25.0
    assert snap.commands[1].outcome == 'NO_ACK'
    odd = model.parse({'vehicles': [{'id': 5, 'xM': 'x', 'batteryPercent': True},
                                    {'no': 'id'}], 'events': 'nope'})  # fmt: skip
    assert len(odd.vehicles) == 1 and odd.vehicles[0].x_m is None
    assert odd.vehicles[0].battery_percent is None and odd.events == ()
    with pytest.raises(ValueError):
        model.parse([])
