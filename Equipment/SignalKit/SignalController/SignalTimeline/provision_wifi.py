#!/usr/bin/env python3
"""Provision the signal ESP32 over USB using the host's saved Wi-Fi profile."""

import argparse
import subprocess
from getpass import getpass
from ipaddress import IPv4Address, IPv4Interface
from time import monotonic, sleep

import serial


def network_value(*args):
    result = subprocess.run(
        ['nmcli', '-e', 'no', *args],
        capture_output=True,
        text=True,
        timeout=8,
        check=False,
    )
    if result.returncode != 0:
        raise ValueError('컴퓨터의 Wi-Fi 설정을 읽을 수 없습니다.')
    return result.stdout.rstrip('\n')


def active_interface():
    devices = network_value('-t', '-f', 'DEVICE,TYPE,STATE', 'device', 'status')
    for line in devices.splitlines():
        interface, kind, state = line.split(':', 2)
        if kind == 'wifi' and state == 'connected':
            return interface
    raise ValueError('연결된 Wi-Fi 인터페이스가 없습니다.')


def request(port, message, prefix, timeout):
    port.reset_input_buffer()
    port.write(message + b'\n')
    deadline = monotonic() + timeout
    while monotonic() < deadline:
        response = port.readline().strip()
        if response.startswith(prefix):
            return response.decode('ascii', errors='replace')
        if response.startswith(b'ERR WIFI_'):
            raise RuntimeError(response.decode('ascii', errors='replace'))
    raise TimeoutError('ESP32가 Wi-Fi 설정 명령에 응답하지 않았습니다.')


def wifi_settings(args):
    iface = args.interface or active_interface()
    agent_ip = args.agent_ip
    if agent_ip is None:
        addresses = network_value(
            '-g', 'IP4.ADDRESS', 'device', 'show', iface
        ).splitlines()
        if not addresses:
            raise ValueError('컴퓨터의 Wi-Fi 인터페이스에 IPv4 주소가 없습니다.')
        agent_ip = IPv4Interface(addresses[0]).ip

    if args.ssid:
        ssid = args.ssid
        password = getpass('Wi-Fi 비밀번호 (개방형 네트워크는 빈칸): ')
    else:
        profile = network_value('-g', 'GENERAL.CON-UUID', 'device', 'show', iface)
        ssid = network_value(
            '-g', '802-11-wireless.ssid', 'connection', 'show', 'uuid', profile
        )
        security = network_value(
            '-g',
            '802-11-wireless-security.key-mgmt',
            'connection',
            'show',
            'uuid',
            profile,
        )
        if security not in {'', '--', 'none', 'wpa-psk'}:
            raise ValueError(
                '개방형 또는 WPA/WPA2 Personal 방식의 2.4 GHz 네트워크를 선택하세요.'
            )
        password = ''
        if security == 'wpa-psk':
            password = network_value(
                '--show-secrets',
                '-g',
                '802-11-wireless-security.psk',
                'connection',
                'show',
                'uuid',
                profile,
            )
            if not password or password == '--':
                raise ValueError(
                    '저장된 Wi-Fi 비밀번호를 읽을 수 없습니다. --ssid를 사용해 터미널에 입력하세요.'
                )

    ssid_bytes = ssid.encode('utf-8')
    password_bytes = password.encode('utf-8')
    if not 1 <= len(ssid_bytes) <= 32 or len(password_bytes) > 64:
        raise ValueError(
            'Wi-Fi 이름 또는 비밀번호 길이가 ESP32 허용 범위를 벗어났습니다.'
        )
    message = (
        f'WIFI {agent_ip} {ssid_bytes.hex()} {password_bytes.hex() or "-"}'.encode(
            'ascii'
        )
    )
    return message


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', default='/dev/ttyUSB0')
    parser.add_argument('--interface', help='NetworkManager Wi-Fi interface name')
    parser.add_argument('--agent-ip', type=IPv4Address)
    parser.add_argument(
        '--ssid', help='Use an SSID and enter its password locally in the terminal'
    )
    parser.add_argument(
        '--status',
        action='store_true',
        help='Read status without saving a configuration',
    )
    args = parser.parse_args()

    try:
        message = None if args.status else wifi_settings(args)
        port = serial.Serial(
            baudrate=115200, timeout=0.25, write_timeout=1, exclusive=True
        )
        port.port = args.port
        port.dtr = False
        port.rts = False
        with port:
            sleep(1.1)
            if message is None:
                print(request(port, b'WIFI_STATUS', b'WIFI_STATUS ', 3))
                return 0
            request(port, b'WIFI_STATUS', b'WIFI_STATUS ', 3)
            print(request(port, message, b'OK WIFI_CONFIG_SAVED', 4))
            sleep(1.5)
            deadline = monotonic() + 22
            while monotonic() < deadline:
                status = request(port, b'WIFI_STATUS', b'WIFI_STATUS ', 2)
                if ' joined=yes ' in status:
                    print(status)
                    return 0
                sleep(0.75)
            print(status)
            return 2
    except (OSError, ValueError, RuntimeError, subprocess.SubprocessError) as error:
        print(error)
        return 1


if __name__ == '__main__':
    raise SystemExit(main())
