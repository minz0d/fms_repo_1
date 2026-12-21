"""doublecam face recognize: measured stereo, identity and turn challenge."""

import argparse
import csv
import os
from pathlib import Path

import cv2

from settings import ROOT
from shape_acquire import shape_acquire
from shape_evaluate import shape_evaluate
from shape_initialize import shape_initialize
from shape_keys import shape_keys
from shape_record import shape_record
from shape_render import shape_render
from shape_selection import choose_face
from shape_state import ShapeState


def run(args: argparse.Namespace) -> None:
    """Own camera/database resources for one GUI session, releasing them on exit."""
    state = ShapeState(args=args)
    try:
        shape_initialize(state)
        with (
            state.csv_path.open('w', newline='') as state.csv_stream,
            state.json_path.open('w') as state.json_stream,
        ):
            state.writer = csv.DictWriter(state.csv_stream, fieldnames=state.header)
            state.writer.writeheader()
            while True:
                try:
                    if shape_acquire(state) is False:
                        continue
                    shape_evaluate(state)
                    shape_render(state)
                    shape_record(state)
                    shape_keys(state)
                except StopIteration:
                    break
    finally:
        if state.detector is not None:
            state.detector.detector.close()
        if state.camera is not None:
            state.camera.close()
        if state.db is not None:
            state.db.close()
        cv2.destroyAllWindows()


def main() -> None:
    """Parse validated CLI options and execute the local experiment."""
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--user-id', default='user01')
    p.add_argument(
        '--database', type=Path, default=ROOT / 'private_profiles/face_users.sqlite3'
    )
    p.add_argument('--calibration', default=str(ROOT / 'calibration.npz'))
    p.add_argument('--allow-experimental-calibration', action='store_true')
    p.add_argument(
        '--remote', default=os.environ.get('STEREO_REMOTE', 'http://127.0.0.1:8765')
    )
    p.add_argument('--camera', type=int, default=0)
    p.add_argument('--identity-threshold', type=float, default=0.5)
    p.add_argument(
        '--sensitivity', choices=['standard', 'responsive'], default='responsive'
    )
    p.add_argument('--turn-mode', choices=['either', 'bilateral'], default='either')
    p.add_argument(
        '--label',
        choices=['unlabelled', 'real', 'photo', 'replay'],
        default='unlabelled',
    )
    args = p.parse_args()
    try:
        run(args)
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()

__all__ = [
    'Path',
    'ROOT',
    'choose_face',
    'ShapeState',
    'shape_initialize',
    'shape_acquire',
    'shape_evaluate',
    'shape_render',
    'shape_record',
    'shape_keys',
]
