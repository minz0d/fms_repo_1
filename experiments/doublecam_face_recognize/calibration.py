"""calibration adapter for the local stereo experiment."""

import json
from pathlib import Path
from typing import Any

import cv2
import numpy as np

from chessboard import align_right_corners, corners
from settings import PATTERN, write_json
from stereo_geometry import geometry


def calibrate(args: Any) -> None:
    folder = Path(args.data)
    records = []
    size = None
    for path in sorted(folder.glob('pair_*.json')):
        meta = json.loads(path.read_text())
        if tuple(meta.get('pattern', PATTERN)) != PATTERN:
            raise ValueError(
                'Saved chessboard pattern differs from configured CHESSBOARD_COLS/ROWS'
            )
        left_pixels = cv2.imread(str(folder / meta['left']))
        r = cv2.imread(str(folder / meta['right']))
        if left_pixels is None or r is None or left_pixels.shape != r.shape:
            raise ValueError(f'Missing/different image size: {path}')
        current_size = tuple(left_pixels.shape[1::-1])
        if size is not None and size != current_size:
            raise ValueError('Camera resolution changed during calibration')
        size = current_size
        lc, rc = (corners(left_pixels), corners(r))
        if lc is not None and rc is not None:
            records.append((lc, rc, path.stem))
    if len(records) < 25:
        raise ValueError(
            f'Need at least 25 usable pairs with varied positions/tilts; found {len(records)}'
        )
    square_x = args.square_x_mm or args.square_mm
    square_y = args.square_y_mm or args.square_mm
    if min(square_x, square_y) <= 0:
        raise ValueError('Square dimensions must be positive')
    obj = np.zeros((PATTERN[0] * PATTERN[1], 3), np.float32)
    obj[:, :2] = np.mgrid[: PATTERN[0], : PATTERN[1]].T.reshape(-1, 2) * [
        square_x,
        square_y,
    ]
    train = [p for i, p in enumerate(records) if i % 5]
    held = [p for i, p in enumerate(records) if not i % 5]
    orientation_f, _ = cv2.findFundamentalMat(
        np.concatenate([p[0] for p in train]),
        np.concatenate([p[1] for p in train]),
        cv2.USAC_MAGSAC,
        1.5,
        0.999,
        10000,
    )
    if orientation_f is None or orientation_f.shape != (3, 3):
        raise ValueError(
            'Cannot establish consistent stereo correspondences from training poses'
        )
    corrections = []

    def align(items: Any) -> Any:
        aligned = []
        for lc, rc, name in items:
            rc, flipped, direct, reverse = align_right_corners(orientation_f, lc, rc)
            if flipped:
                corrections.append(
                    {
                        'pair': name,
                        'operation': 'reverse_right_corner_order',
                        'before_median_epipolar_px': direct,
                        'after_median_epipolar_px': reverse,
                    }
                )
            aligned.append((lc, rc, name))
        return aligned

    train, held = (align(train), align(held))
    objects = [obj.copy() for _ in train]
    ls, rs = ([p[0] for p in train], [p[1] for p in train])
    rms1, k1, d1, _, _ = cv2.calibrateCamera(objects, ls, size, None, None)
    rms2, k2, d2, _, _ = cv2.calibrateCamera(objects, rs, size, None, None)
    rms, k1, d1, k2, d2, r, t, e, f = cv2.stereoCalibrate(
        objects,
        ls,
        rs,
        k1,
        d1,
        k2,
        d2,
        size,
        flags=cv2.CALIB_USE_INTRINSIC_GUESS,
        criteria=(cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 100, 1e-07),
    )
    cal = dict(K1=k1, K2=k2, D1=d1, D2=d2, R=r, T=t, E=e, F=f)
    epi_errors, square_errors = ([], [])
    valid_depth = True
    for lc, rc, _ in held:
        try:
            xyz, _, epi = geometry(cal, lc, rc)
            grid = xyz.reshape(PATTERN[1], PATTERN[0], 3)
            vertical = np.linalg.norm(np.diff(grid, axis=0), axis=2).ravel()
            horizontal = np.linalg.norm(np.diff(grid, axis=1), axis=2).ravel()
            square_errors.extend(
                np.r_[
                    np.abs(vertical - square_y) / square_y,
                    np.abs(horizontal - square_x) / square_x,
                ]
            )
            epi_errors.append(epi)
        except ValueError:
            valid_depth = False
    epi_max = float(max(epi_errors)) if epi_errors else None
    square_p95 = float(np.percentile(square_errors, 95)) if square_errors else None
    accepted = bool(
        valid_depth
        and epi_max is not None
        and (square_p95 is not None)
        and (max(rms1, rms2, rms) < 1.5)
        and (epi_max < 2)
        and (square_p95 < 0.15)
    )
    report = {
        'accepted': accepted,
        'data_directory': str(folder.resolve()),
        'pattern': PATTERN,
        'train_pairs': len(train),
        'held_out_pairs': len(held),
        'corner_order_corrections': corrections,
        'optimization': 'joint stereo refinement after monocular initialization',
        'left_rms_px': float(rms1),
        'right_rms_px': float(rms2),
        'stereo_rms_px': float(rms),
        'held_out_max_epipolar_p95_px': epi_max,
        'held_out_square_relative_error_p95': square_p95,
        'baseline_mm': float(np.linalg.norm(t)),
        'square_x_mm': square_x,
        'square_y_mm': square_y,
        'image_size': size,
        'note': 'Research quality gates, not a liveness acceptance threshold. Recalibrate after moving either camera.',
    }
    out = Path(args.output)
    out.parent.mkdir(parents=True, exist_ok=True)
    np.savez(out, **cal, image_size=np.array(size), accepted=np.array(accepted))
    write_json(out.with_suffix('.json'), report)
    print(json.dumps(report, indent=2))
    if not accepted:
        raise SystemExit(
            'Calibration rejected. Collect sharper, more varied board poses; check corner ordering and camera rigidity.'
        )
