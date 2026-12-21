"""Camera preview and paired chessboard capture; no authentication decisions."""

import argparse
import json
import time
from pathlib import Path

import cv2
import numpy as np

from camera import Camera
from chessboard import corners
from remote import Remote
from settings import PATTERN, write_json


def live(args: argparse.Namespace) -> None:
    """Preview/capture matched pairs. Press C to save a varied, sharp board pose."""
    if args.mode not in ('preview', 'collect'):
        raise ValueError('Use face_shape_app.py for dense face measurement and logging')
    folder = Path(args.output)
    folder.mkdir(parents=True, exist_ok=True)
    signatures = []
    for saved in sorted(folder.glob('pair_*.json')):
        meta = json.loads(saved.read_text())
        if tuple(meta.get('pattern', PATTERN)) != PATTERN:
            raise ValueError('Existing capture uses another inner-corner pattern')
        if 'signature' in meta:
            signatures.append(np.array(meta['signature']))
    camera = Camera(args.camera)
    remote = Remote(args.remote, args.token)
    status = 'Keep both cameras fixed; C: capture, Q: quit'
    try:
        while True:
            local = camera.latest()
            if local is None:
                time.sleep(0.01)
                continue
            left = local[2]
            right = np.zeros_like(left)
            lc = rc = None
            good = False
            try:
                stamp, _, right = remote.frame()
                local = camera.nearest(stamp)
                if local is None:
                    continue
                lt, _, left = local
                if left.shape != right.shape:
                    raise ValueError('Both cameras need identical resolution')
                gap = abs(lt - stamp) / 1e6
                age = (time.monotonic_ns() - stamp) / 1e6
                good = (
                    gap <= args.max_gap_ms
                    and remote.uncertainty / 1e6 <= 20
                    and 0 <= age < 400
                )
                if args.mode == 'collect':
                    lc, rc = corners(left), corners(right)
                status = f'gap {gap:.1f} ms; clock +/-{remote.uncertainty / 1e6:.1f} ms; age {age:.0f} ms'
            except (OSError, ValueError) as error:
                status = str(error)[:120]
            canvas = np.hstack([left.copy(), right.copy()])
            if lc is not None:
                cv2.drawChessboardCorners(canvas, PATTERN, lc, True)
            if rc is not None:
                shifted = rc.copy()
                shifted[:, :, 0] += left.shape[1]
                cv2.drawChessboardCorners(canvas, PATTERN, shifted, True)
            cv2.putText(
                canvas,
                status,
                (10, 25),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.45,
                (0, 200, 255),
                1,
            )
            cv2.imshow('doublecam face recognize - calibration capture', canvas)
            key = cv2.waitKey(1) & 255
            if key == ord('q'):
                break
            if key != ord('c') or args.mode != 'collect':
                continue
            if not good or lc is None or rc is None:
                status = 'Not saved: both boards and reliable timing required'
                continue
            signature = np.r_[lc.reshape(-1, 2).ravel(), rc.reshape(-1, 2).ravel()]
            if (
                signatures
                and min(
                    float(np.sqrt(np.mean((signature - s) ** 2))) for s in signatures
                )
                < 12
            ):
                status = 'Not saved: move/tilt the board to a different pose'
                continue
            count = 0
            while (folder / f'pair_{count:03d}.json').exists():
                count += 1
            name = f'pair_{count:03d}'
            for side, frame in (('left', left), ('right', right)):
                if not cv2.imwrite(str(folder / f'{name}_{side}.png'), frame):
                    raise OSError('Could not write calibration image')
            write_json(
                folder / f'{name}.json',
                dict(
                    left=f'{name}_left.png',
                    right=f'{name}_right.png',
                    pattern=PATTERN,
                    gap_ms=gap,
                    clock_uncertainty_ms=remote.uncertainty / 1e6,
                    signature=signature.tolist(),
                ),
            )
            signatures.append(signature)
            print(f'Saved {name}', flush=True)
    finally:
        camera.close()
        cv2.destroyAllWindows()
