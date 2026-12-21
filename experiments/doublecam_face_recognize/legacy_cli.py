import argparse
import os

from calibration import calibrate
from capture_app import live
from chessboard import board
from legacy_summary import summarize
from sender import sender
from settings import CALIBRATION_DATA, ROOT


def main() -> None:
    """Parse validated CLI options and execute the local experiment."""
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest='mode', required=True)
    p = sub.add_parser('sender')
    p.add_argument('--camera', type=int, default=0)
    p.add_argument('--bind', default='0.0.0.0')
    p.add_argument('--port', type=int, default=8765)
    p.add_argument('--token', default=os.environ.get('STEREO_LAB_TOKEN'))
    p = sub.add_parser('board')
    p.add_argument('--square-mm', type=float, default=25)
    p.add_argument('--output', default=str(ROOT / 'board'))
    p = sub.add_parser('calibrate')
    p.add_argument('--data', default=str(CALIBRATION_DATA))
    p.add_argument('--square-mm', type=float, default=25)
    p.add_argument(
        '--square-x-mm',
        type=float,
        default=float(os.environ['CHESSBOARD_SQUARE_X_MM'])
        if 'CHESSBOARD_SQUARE_X_MM' in os.environ
        else None,
    )
    p.add_argument(
        '--square-y-mm',
        type=float,
        default=float(os.environ['CHESSBOARD_SQUARE_Y_MM'])
        if 'CHESSBOARD_SQUARE_Y_MM' in os.environ
        else None,
    )
    p.add_argument('--output', default=str(ROOT / 'calibration.npz'))
    for mode in ('preview', 'collect'):
        p = sub.add_parser(mode)
        p.add_argument('--camera', type=int, default=0)
        p.add_argument(
            '--remote', default=os.environ.get('STEREO_REMOTE', 'http://127.0.0.1:8765')
        )
        p.add_argument('--token', default=os.environ.get('STEREO_LAB_TOKEN', ''))
        p.add_argument('--max-gap-ms', type=float, default=40)
        p.add_argument(
            '--output',
            default=str(CALIBRATION_DATA if mode == 'collect' else ROOT / 'results'),
        )
        p.add_argument('--calibration', default=str(ROOT / 'calibration.npz'))
        p.add_argument(
            '--allow-experimental-calibration',
            action='store_true',
            help='Permit explicitly requested research use of a calibration that failed strict gates',
        )
        p.add_argument('--model', default=str(ROOT / 'models/face_landmarker.task'))
        p.add_argument(
            '--label', choices=('real', 'photo', 'replay', 'bent_photo'), default='real'
        )
        p.add_argument('--subject', default='anonymous_01')
        p.add_argument('--seconds', type=float, default=30)
    p = sub.add_parser('summarize')
    p.add_argument('--data', default=str(ROOT / 'results'))
    args = parser.parse_args()
    if hasattr(args, 'seconds') and args.seconds <= 0:
        parser.error('--seconds must be positive')
    if args.mode == 'sender':
        sender(args)
    elif args.mode == 'board':
        board(args)
    elif args.mode == 'calibrate':
        calibrate(args)
    elif args.mode == 'summarize':
        summarize(args)
    else:
        live(args)
