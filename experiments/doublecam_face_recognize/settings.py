"""Paths, board dimensions and JSON boundary for the local experiment."""

import json
import os
from pathlib import Path
from typing import Any

ROOT = Path(__file__).resolve().parent
CALIBRATION_DATA = Path(
    os.environ.get('LAB_CALIBRATION_DATA', str(ROOT / 'calibration_pairs'))
)
if not CALIBRATION_DATA.is_absolute():
    CALIBRATION_DATA = ROOT / CALIBRATION_DATA
PATTERN = (
    int(os.environ.get('CHESSBOARD_COLS', '8')),
    int(os.environ.get('CHESSBOARD_ROWS', '6')),
)
if min(PATTERN) < 3:
    raise ValueError('Need at least three inner corners per axis')
IDS = [1, 33, 263, 61, 291, 234, 454, 10, 152]
WINDOW = 'doublecam face recognize · 얼굴 입체도 검사'


def write_json(path: Any, value: Any) -> None:
    Path(path).parent.mkdir(parents=True, exist_ok=True)
    Path(path).write_text(
        json.dumps(value, indent=2, ensure_ascii=False, allow_nan=False),
        encoding='utf-8',
    )
