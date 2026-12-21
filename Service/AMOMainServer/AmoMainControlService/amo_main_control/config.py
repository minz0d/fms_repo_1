"""Settings read from environment variables.

Secrets (database DSN, JWT key, dev password) are never printed: repr=False.
"""

from __future__ import annotations

import os
from dataclasses import dataclass, field

# HTTP port for the AI Interface and health checks. The customer app talks to
# the Web Service, which reaches Main Control over TCP (docs/architecture.md).
DEFAULT_HTTP_PORT = 18088
# TCP port of the PyQt FMS (interfaces/tcp).
DEFAULT_FMS_PORT = 18087


def _port(name: str, default: int) -> int:
    port = int(os.environ.get(name, str(default)))
    if not 1 <= port <= 65535:
        raise ValueError(f'{name} must be a valid TCP port.')
    return port


def _domains(text: str) -> tuple[int, ...]:
    domains = tuple(int(d) for d in text.replace(' ', '').split(',') if d)
    if any(not 0 <= d <= 232 for d in domains):
        raise ValueError('AMO_ROS_DOMAINS must be ROS domain ids 0-232.')
    return domains


def _board_domain(text: str) -> int | None:
    """AMO_SIGNAL_BOARDS: '' off, '1' the boards' own domain 71, or a domain id."""
    text = text.strip()
    if text in ('', '0'):
        return None
    domain = 71 if text == '1' else int(text)
    if not 0 <= domain <= 232:
        raise ValueError('AMO_SIGNAL_BOARDS must be 1 or a ROS domain id 0-232.')
    return domain


def _rule(text: str) -> str:
    if text not in ('occupancy', 'reservation'):
        raise ValueError('AMO_TRAFFIC must be occupancy or reservation.')
    return text


@dataclass(frozen=True, slots=True)
class Settings:
    host: str = '0.0.0.0'
    http_port: int = DEFAULT_HTTP_PORT
    # Loopback by default: the frame has no TLS, so the LAN needs a decision.
    fms_host: str = '127.0.0.1'
    fms_port: int = DEFAULT_FMS_PORT
    # libpq connection string; may hold a password, so never printed.
    db_dsn: str = field(default='', repr=False)
    jwt_secret: str = field(default='', repr=False)
    session_ttl_s: float = 12 * 3600
    # Mock vehicles instead of ROS 2 (Stage 5). Never physical results.
    simulation: bool = False
    # Without a database: password of the in-memory admin@amo.local account.
    dev_password: str = field(default='', repr=False)
    sim_ride_every_s: float = 30.0
    # ROS 2 domains to serve /amo/register in (Pinky 1-4 = 30-33). Empty: no ROS.
    ros_domains: tuple[int, ...] = ()
    vehicle_nos: tuple[str, ...] = ('PINKY-01', 'PINKY-02', 'PINKY-03', 'PINKY-04')
    # Where idle vehicles go (ROS mode). DEPOT needs the depot-aisle turn the
    # driving brain does not have yet (KC-154); a kerb stop avoids the yard.
    home_place_key: str = 'DEPOT'
    # Idle vehicles wait at the map's stands (W1-W4) instead of going home.
    use_stands: bool = False
    # Junction and merge rule: occupancy (default) or reservation.
    junction_rule: str = 'occupancy'
    # Road groups of the map no route may use, e.g. the ones a real robot cannot
    # drive yet. Stops on them cannot be booked.
    avoid_roads: tuple[str, ...] = ()
    # Single lanes routes keep off, e.g. junction turns not yet driven on the track.
    avoid_lanes: tuple[str, ...] = ()
    # ROS mode: Main Control runs the junction signal plan and sends it to robots.
    signal_master: bool = True
    signal_boards_domain: int | None = None

    @classmethod
    def from_env(cls) -> Settings:
        return cls(
            host=os.environ.get('AMO_HTTP_HOST', '0.0.0.0'),
            http_port=_port('AMO_HTTP_PORT', DEFAULT_HTTP_PORT),
            fms_host=os.environ.get('AMO_FMS_HOST', '127.0.0.1'),
            fms_port=_port('AMO_FMS_PORT', DEFAULT_FMS_PORT),
            db_dsn=os.environ.get('AMO_DB_DSN', ''),
            jwt_secret=os.environ.get('AMO_JWT_SECRET', ''),
            session_ttl_s=float(os.environ.get('AMO_SESSION_TTL_S', 12 * 3600)),
            simulation=os.environ.get('AMO_SIMULATION', '') == '1',
            dev_password=os.environ.get('AMO_DEV_PASSWORD', ''),
            sim_ride_every_s=float(os.environ.get('AMO_SIM_RIDE_EVERY_S', 30)),
            ros_domains=_domains(os.environ.get('AMO_ROS_DOMAINS', '')),
            vehicle_nos=tuple(
                n.strip()
                for n in os.environ.get(
                    'AMO_VEHICLE_NOS', 'PINKY-01,PINKY-02,PINKY-03,PINKY-04'
                ).split(',')
                if n.strip()
            ),
            home_place_key=os.environ.get('AMO_HOME_PLACE', 'DEPOT'),
            use_stands=os.environ.get('AMO_STANDS', '') == '1',
            junction_rule=_rule(os.environ.get('AMO_TRAFFIC', 'occupancy')),
            signal_master=os.environ.get('AMO_SIGNAL_MASTER', '1') != '0',
            signal_boards_domain=_board_domain(os.environ.get('AMO_SIGNAL_BOARDS', '')),
            avoid_roads=tuple(
                r.strip()
                for r in os.environ.get('AMO_AVOID_ROADS', '').split(',')
                if r.strip()
            ),
            avoid_lanes=tuple(
                k.strip()
                for k in os.environ.get('AMO_AVOID_LANES', '').split(',')
                if k.strip()
            ),
        )
