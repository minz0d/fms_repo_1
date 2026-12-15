"""Command-line staff client for the FMS TCP port: rides and operator commands.

For tests on the track while the customer app and the vision passenger check
are not connected. Signs in with a staff account (ADMIN or OPERATOR):

    export AMO_FMS_EMAIL=admin@amo.local        # password is asked, or AMO_FMS_PASSWORD
    amo-fms status
    amo-fms commands [-n 15]                    # newest commands: type, status, outcome
    amo-fms events [-n 15]                      # newest events (vehicle reports, dispatch)
    amo-fms ride S1 S2                          # enter a ride S1 -> S2
    amo-fms board 7                             # "출발": passenger of ride 7 is on board
    amo-fms alight 7                            # passenger got off
    amo-fms cancel 7
    amo-fms stop 1 | resume 1 | approve 1
    amo-fms recall 1                            # out of service and home (dispatch OFF)
    amo-fms enable 1 | disable 1                # back into / out of dispatch
"""

from __future__ import annotations

import argparse
import getpass
import json
import os
import socket
import sys
import uuid
from base64 import b64decode, b64encode
from typing import Any

from amo_main_control.config import DEFAULT_FMS_PORT


class FmsError(RuntimeError):
    def __init__(self, status: int, detail: Any) -> None:
        super().__init__(f'{status} {detail}')
        self.status, self.detail = status, detail


def call(
    host: str, port: int, method: str, path: str, token: str = '', body=None
) -> Any:
    """One request frame, one answer frame (interfaces/tcp)."""
    headers = {'accept': ['application/json']}
    if token:
        headers['authorization'] = [f'Bearer {token}']
    if body is not None:
        headers['content-type'] = ['application/json']
    payload = json.dumps(
        {
            'method': method,
            'path': path,
            'headers': headers,
            'body': b64encode(json.dumps(body).encode()).decode() if body else '',
        }
    ).encode()
    with socket.create_connection((host, port), timeout=10) as conn:
        conn.sendall(len(payload).to_bytes(4, 'big') + payload)
        data = b''
        while chunk := conn.recv(65536):
            data += chunk
    if len(data) < 4:
        raise FmsError(502, 'no answer')
    envelope = json.loads(data[4 : 4 + int.from_bytes(data[:4], 'big')])
    raw = b64decode(envelope.get('body') or '')
    answer = json.loads(raw) if raw else None
    if envelope['status'] >= 400:
        detail = answer.get('detail') if isinstance(answer, dict) else answer
        raise FmsError(envelope['status'], detail)
    return answer


def _login(host: str, port: int) -> str:
    email = os.environ.get('AMO_FMS_EMAIL') or input('email: ')
    password = os.environ.get('AMO_FMS_PASSWORD') or getpass.getpass('password: ')
    answer = call(
        host,
        port,
        'POST',
        '/api/auth/login',
        body={'email': email, 'password': password},
    )
    return answer['token']


def _status(snapshot: dict[str, Any]) -> str:
    lines = ['vehicles:']
    for v in snapshot.get('vehicles', []):
        battery = v.get('batteryPercent')
        pose = (
            f'({v["xM"]:.2f}, {v["yM"]:.2f})'
            if v.get('xM') is not None and v.get('yM') is not None
            else '(no status yet)'
        )
        lines.append(
            f'  {v["id"]:>3} {v["vehicleNo"]:<9} {v["status"]:<14} '
            f'{v["connection"]:<12} battery {"-" if battery is None else round(battery)}%'
            f'  {pose}'
            + ('  NEEDS OPERATOR' if v.get('needsOperator') else '')
            + (f'  [{v["unavailableReason"]}]' if v.get('unavailableReason') else '')
        )
    lines.append('rides:')
    for r in snapshot.get('requests', [])[-10:]:
        lines.append('  ' + json.dumps(r, ensure_ascii=False))
    return '\n'.join(lines)


def _commands(snapshot: dict[str, Any], limit: int) -> str:
    """The newest commands first: what Main Control sent and what came back."""
    lines = ['commands (newest first):']
    for c in snapshot.get('commands', [])[:limit]:
        lines.append(
            f'  {c["id"]:>4} {str(c.get("vehicle") or "-"):<9} {c["type"]:<12} '
            f'{str(c.get("target") or ""):<16} {c["status"]:<9} '
            f'{c.get("outcome") or ""}  {c["issuedAt"]}'
        )
    return '\n'.join(lines)


def _events(snapshot: dict[str, Any], limit: int) -> str:
    lines = ['events (newest first):']
    for e in snapshot.get('events', [])[:limit]:
        lines.append(
            f'  {e["time"]}  {str(e.get("vehicle") or "-"):<9} {e["type"]:<20} '
            f'{e.get("detail") or ""}'
        )
    return '\n'.join(lines)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(prog='amo-fms', description=__doc__.split('\n')[0])
    parser.add_argument('--host', default=os.environ.get('AMO_FMS_HOST', '127.0.0.1'))
    parser.add_argument(
        '--port',
        type=int,
        default=int(os.environ.get('AMO_FMS_PORT', DEFAULT_FMS_PORT)),
    )
    sub = parser.add_subparsers(dest='command', required=True)
    sub.add_parser('status')
    for name in ('commands', 'events'):
        sub.add_parser(name).add_argument('-n', type=int, default=15, dest='limit')
    ride = sub.add_parser('ride')
    ride.add_argument('pickup')
    ride.add_argument('destination')
    for name in ('board', 'alight', 'cancel'):
        sub.add_parser(name).add_argument('request_id', type=int)
    for name in ('stop', 'resume', 'approve', 'recall', 'enable', 'disable'):
        sub.add_parser(name).add_argument('vehicle_id', type=int)
    args = parser.parse_args(argv)
    host, port = args.host, args.port

    try:
        token = _login(host, port)
        command = args.command
        if command == 'status':
            print(_status(call(host, port, 'GET', '/api/operations', token)))
            return 0
        if command in ('commands', 'events'):
            snapshot = call(host, port, 'GET', '/api/operations', token)
            show = _commands if command == 'commands' else _events
            print(show(snapshot, args.limit))
            return 0
        if command == 'ride':
            body = {
                'pickup': args.pickup,
                'destination': args.destination,
                'idempotencyKey': uuid.uuid4().hex,
            }
            answer = call(host, port, 'POST', '/api/rides', token, body)
        elif command in ('board', 'alight'):
            kind = 'BOARDING' if command == 'board' else 'ALIGHTING'
            path = f'/api/rides/{args.request_id}/passenger-checks'
            answer = call(host, port, 'POST', path, token, {'checkKind': kind})
        elif command == 'cancel':
            path = f'/api/rides/{args.request_id}/cancellations'
            answer = call(host, port, 'POST', path, token)
        elif command in ('enable', 'disable'):
            path = f'/api/vehicles/{args.vehicle_id}/dispatch-enabled'
            body = {'enabled': command == 'enable'}
            answer = call(host, port, 'PUT', path, token, body)
        else:
            action = 'restart-approval' if command == 'approve' else command
            path = f'/api/vehicles/{args.vehicle_id}/{action}'
            answer = call(host, port, 'POST', path, token)
        print(json.dumps(answer, ensure_ascii=False))
        return 0
    except FmsError as error:
        print(f'refused: {error.status} {error.detail}', file=sys.stderr)
        return 1
    except OSError as error:
        print(f'cannot reach the FMS port {host}:{port}: {error}', file=sys.stderr)
        return 2


if __name__ == '__main__':
    raise SystemExit(main())
