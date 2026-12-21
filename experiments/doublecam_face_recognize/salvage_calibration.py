"""Reuse flatter existing poses; retain all original held-out poses for checks."""

import argparse
from pathlib import Path

import cv2
import numpy as np

from stereo_lab import PATTERN, ROOT, align_right_corners, corners, geometry, write_json


def main() -> None:
    """Parse validated CLI options and execute the local experiment."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--data', default=str(ROOT / 'calibration_pairs'))
    parser.add_argument(
        '--output', default=str(ROOT / 'results/salvage_strict_candidate.npz')
    )
    parser.add_argument('--max-planar-rms', type=float, default=1.0)
    parser.add_argument('--square-x-mm', type=float, default=30)
    parser.add_argument('--square-y-mm', type=float, default=29)
    args = parser.parse_args()
    import json

    obj = np.zeros((PATTERN[0] * PATTERN[1], 3), np.float32)
    obj[:, :2] = np.mgrid[: PATTERN[0], : PATTERN[1]].T.reshape(-1, 2) * [
        args.square_x_mm,
        args.square_y_mm,
    ]
    records, audit = [], []
    size = None
    for index, path in enumerate(sorted(Path(args.data).glob('pair_*.json'))):
        meta = json.loads(path.read_text())
        points, residuals = [], []
        for side in ('left', 'right'):
            frame = cv2.imread(str(path.parent / meta[side]))
            if frame is None:
                raise ValueError(f'Missing {side} image for {path}')
            current_size = frame.shape[1::-1]
            if size is not None and size != current_size:
                raise ValueError('Mixed image sizes')
            size = current_size
            pts = corners(frame)
            if pts is None:
                raise ValueError(
                    f'Incomplete board: {path.name}/{side}; no silent exclusion'
                )
            h, _ = cv2.findHomography(obj[:, :2], pts, 0)
            delta = cv2.perspectiveTransform(obj[:, None, :2], h).reshape(
                -1, 2
            ) - pts.reshape(-1, 2)
            residuals.append(float(np.sqrt(np.mean(np.sum(delta**2, axis=1)))))
            points.append(pts)
        held_out = index % 5 == 0
        record = (points[0], points[1], path.stem, held_out, max(residuals))
        records.append(record)
        audit.append(
            dict(
                pair=path.stem,
                role='held_out' if held_out else 'training',
                left_planar_rms_px=residuals[0],
                right_planar_rms_px=residuals[1],
            )
        )
    training_all = [p for p in records if not p[3]]
    fundamental, _ = cv2.findFundamentalMat(
        np.concatenate([p[0] for p in training_all]),
        np.concatenate([p[1] for p in training_all]),
        cv2.USAC_MAGSAC,
        1.5,
        0.999,
        10000,
    )
    if fundamental is None or fundamental.shape != (3, 3):
        raise ValueError('No consistent stereo correspondences')
    training, validation, corrected = [], [], []
    for left, right, name, held_out, planar_rms in records:
        right, flipped, _, _ = align_right_corners(fundamental, left, right)
        if flipped:
            corrected.append(name)
        if held_out:
            validation.append((left, right, name))
        elif planar_rms <= args.max_planar_rms:
            training.append((left, right, name))
    if len(training) < 6 or len(validation) < 5:
        raise ValueError(
            'Too few retained training/validation poses for this exploratory fit'
        )
    flags = (
        cv2.CALIB_FIX_K1
        | cv2.CALIB_FIX_K2
        | cv2.CALIB_FIX_K3
        | cv2.CALIB_ZERO_TANGENT_DIST
    )
    objects = [obj.copy() for _ in training]
    left, right = [p[0] for p in training], [p[1] for p in training]
    rms1, k1, d1, _, _ = cv2.calibrateCamera(
        objects, left, size, None, None, flags=flags
    )
    rms2, k2, d2, _, _ = cv2.calibrateCamera(
        objects, right, size, None, None, flags=flags
    )
    rms, k1, d1, k2, d2, rotation, translation, essential, f = cv2.stereoCalibrate(
        objects,
        left,
        right,
        k1,
        d1,
        k2,
        d2,
        size,
        flags=flags | cv2.CALIB_USE_INTRINSIC_GUESS,
        criteria=(cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 150, 1e-8),
    )
    cal = dict(K1=k1, K2=k2, D1=d1, D2=d2, R=rotation, T=translation, E=essential, F=f)
    checks, depth_valid = [], True
    for left, right, name in validation:
        try:
            xyz, reproj, epi = geometry(cal, left, right)
            grid = xyz.reshape(PATTERN[1], PATTERN[0], 3)
            errors = np.r_[
                np.abs(
                    np.linalg.norm(np.diff(grid, axis=0), axis=2).ravel()
                    - args.square_y_mm
                )
                / args.square_y_mm,
                np.abs(
                    np.linalg.norm(np.diff(grid, axis=1), axis=2).ravel()
                    - args.square_x_mm
                )
                / args.square_x_mm,
            ]
            checks.append(
                dict(
                    pair=name,
                    epipolar_p95_px=epi,
                    reprojection_p95_px=reproj,
                    edge_relative_error_p95=float(np.percentile(errors, 95)),
                )
            )
        except ValueError:
            depth_valid = False
            checks.append(dict(pair=name, error='Invalid depth'))
    accepted = bool(
        depth_valid
        and max(rms1, rms2, rms) < 1.5
        and max(p['epipolar_p95_px'] for p in checks) < 2
        and max(p['edge_relative_error_p95'] for p in checks) < 0.15
    )
    report = dict(
        accepted=accepted,
        source_directory=str(Path(args.data).resolve()),
        training_pairs=[p[2] for p in training],
        validation=checks,
        per_pair_audit=audit,
        excluded_training=[p[2] for p in training_all if p[4] > args.max_planar_rms],
        corner_order_corrections=corrected,
        max_planar_rms_px=args.max_planar_rms,
        camera_model='pinhole; selected during training-pose model comparison',
        left_rms_px=float(rms1),
        right_rms_px=float(rms2),
        stereo_rms_px=float(rms),
        baseline_mm=float(np.linalg.norm(translation)),
        square_x_mm=args.square_x_mm,
        square_y_mm=args.square_y_mm,
        use='EXPLORATORY_ONLY' if not accepted else 'CALIBRATION_QUALITY_GATES_PASSED',
        note='Existing held-out poses were used for development checks, not a fresh independent performance test. No authentication accuracy is established.',
    )
    output = Path(args.output)
    output.parent.mkdir(parents=True, exist_ok=True)
    np.savez(output, **cal, image_size=np.array(size), accepted=np.array(accepted))
    write_json(output.with_suffix('.json'), report)
    print(json.dumps(report, indent=2))


if __name__ == '__main__':
    main()
