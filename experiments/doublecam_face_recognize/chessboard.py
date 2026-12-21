"""chessboard adapter for the local stereo experiment."""

from pathlib import Path
from typing import Any

import cv2
import numpy as np

from settings import PATTERN


def corners(frame: Any) -> np.ndarray | None:
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    ok, points = cv2.findChessboardCornersSB(
        gray, PATTERN, cv2.CALIB_CB_NORMALIZE_IMAGE
    )
    # Even-by-even inner-corner patterns admit a 180-degree ordering ambiguity.
    # Keep the same image-top-left orientation in both views; collection assumes
    # modest board roll (<30 degrees), as described in the experiment guide.
    if ok and points[0, 0].sum() > points[-1, 0].sum():
        points = points[::-1].copy()
    return points if ok else None


def align_right_corners(fundamental: Any, left: Any, right: Any) -> Any:
    """Resolve 180-degree board ordering using a model fitted on training poses."""
    a = np.c_[left.reshape(-1, 2), np.ones(len(left))]
    lines = a @ fundamental.T

    def score(points: Any) -> Any:
        b = np.c_[points.reshape(-1, 2), np.ones(len(points))]
        return float(
            np.median(
                np.abs(np.sum(b * lines, axis=1))
                / np.maximum(np.linalg.norm(lines[:, :2], axis=1), 1e-12)
            )
        )

    direct, reverse = score(right), score(right[::-1])
    flipped = direct > 5 and reverse < 1.5 and reverse < direct / 4
    return right[::-1].copy() if flipped else right, flipped, direct, reverse


def board(args: Any) -> None:
    target = Path(args.output)
    target.mkdir(parents=True, exist_ok=True)
    square = args.square_mm
    columns, rows = PATTERN[0] + 1, PATTERN[1] + 1
    width, height = columns * square, rows * square
    x0, y0 = (297 - width) / 2, (210 - height) / 2
    if min(x0, y0) < 5:
        raise ValueError('Board too large for A4 landscape')
    svg = [
        '<svg xmlns="http://www.w3.org/2000/svg" width="297mm" height="210mm" viewBox="0 0 297 210">',
        '<rect width="297" height="210" fill="white"/>',
    ]
    for y in range(rows):
        for x in range(columns):
            if (x + y) % 2 == 0:
                svg.append(
                    f'<rect x="{x0 + x * square}" y="{y0 + y * square}" width="{square}" height="{square}" fill="black"/>'
                )
    svg.append(
        f'<text x="{x0}" y="{y0 - 5}" font-size="4">{PATTERN[0]} x {PATTERN[1]} inner corners; {square:g} mm squares; print 100% / actual size</text></svg>'
    )
    (target / 'chessboard_A4.svg').write_text('\n'.join(svg))
    image = np.full((rows * 100, columns * 100), 255, np.uint8)
    for y in range(rows):
        for x in range(columns):
            if (x + y) % 2 == 0:
                image[y * 100 : (y + 1) * 100, x * 100 : (x + 1) * 100] = 0
    cv2.imwrite(str(target / 'chessboard.png'), image)
    print(
        f'Print {target / "chessboard_A4.svg"} at actual size, on rigid flat backing. Measure a square: {square} mm.'
    )
