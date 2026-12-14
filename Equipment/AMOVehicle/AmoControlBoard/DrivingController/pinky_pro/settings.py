"""Shared straight-course geometry. SI units, axle origin, forward X, left Y."""

import math
import os
import re

ROBOT = os.getenv('PINKY_CAMERA_ID', 'pinky110_preview')
if not re.fullmatch('[a-zA-Z][a-zA-Z0-9_]{0,31}', ROBOT):
    raise ValueError('Invalid camera identifier')
FRAME = f'{ROBOT}/base_footprint'
NS = f'/amo/{ROBOT}/autodrive'
CAMERA = f'/amo/{ROBOT}/camera/compressed'
SCAN = '/scan'
WIDTH, HEIGHT = 640, 480
NOSE_M = 0.060
REAR_M = 0.073
CAMERA_X_M = 0.035
LANE_WIDTH_M = 0.19
STRIPE_M = 0.025
GAP_M = 0.05
TOLERANCE_M = 0.01
TRACK_M = 0.0961
WHEEL_RADIUS_M = 0.027
TICK_M = 2 * math.pi * WHEEL_RADIUS_M / 4096
RAW_MPS = 2 * math.pi * WHEEL_RADIUS_M * 0.229 / 60
MAX_SPEED_MPS = 0.050
LIMITS = {30: 0.030, 50: MAX_SPEED_MPS}
ACCEL_MPS2 = 0.08
DECEL_MPS2 = 0.075
DELAY_S = 0.15
CONTROL_S = 0.05
STILL_MPS = 0.003
CREEP_MPS = 0.012
MAX_BLIND_M = 0.08
MAX_AGE_NS = 400_000_000
OPERATOR_NS = 280_000_000
SCAN_TIMEOUT_S = 0.22
WARMUP_S = 3.0
VERSION = 1


def speed_cap(room_m: float, speed_mps: float) -> float:
    return min(
        MAX_SPEED_MPS,
        math.sqrt(2 * DECEL_MPS2 * max(0.0, room_m - speed_mps * DELAY_S)),
    )


def braking_distance(speed_mps: float) -> float:
    return speed_mps * DELAY_S + speed_mps**2 / (2 * DECEL_MPS2)


def fingerprint() -> str:
    from hashlib import sha256
    from pathlib import Path

    digest = sha256()
    for source in sorted(Path(__file__).parent.glob('*.py')):
        digest.update(source.name.encode())
        digest.update(sha256(source.read_bytes()).digest())
    return digest.hexdigest()
