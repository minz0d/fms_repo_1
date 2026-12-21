"""Compatibility CLI for the original two-computer stereo experiment."""

from camera import Camera
from chessboard import align_right_corners, board, corners
from landmarks import Landmarks
from remote import Remote
from settings import CALIBRATION_DATA, IDS, PATTERN, ROOT, write_json
from stereo_geometry import face_metrics, geometry


def main() -> None:
    """Dispatch the local CLI without connecting to operational vehicle services."""
    from legacy_cli import main as cli

    cli()


if __name__ == '__main__':
    main()

__all__ = [
    'ROOT',
    'PATTERN',
    'IDS',
    'write_json',
    'CALIBRATION_DATA',
    'Camera',
    'Remote',
    'board',
    'corners',
    'align_right_corners',
    'geometry',
    'face_metrics',
    'Landmarks',
]
