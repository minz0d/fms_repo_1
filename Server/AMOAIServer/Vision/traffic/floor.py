"""Classify two bands of the road image using the red floor covering."""

from dataclasses import dataclass

import cv2
import numpy as np


ENTRY_ROW = 0.65
EXIT_ROW = 0.90
BAND_WIDTH_FRACTION = 0.612
MIN_RED_FRACTION = 0.10


@dataclass
class FloorBand:
    box: tuple[int, int, int, int]
    red_fraction: float
    state: str


def band_boxes(height, width, entry_row=ENTRY_ROW, exit_row=EXIT_ROW):
    half_width = BAND_WIDTH_FRACTION / 2
    left = round(width * (0.5 - half_width))
    right = round(width * (0.5 + half_width))
    return [
        (left, round(height * (row - 0.04)), right, round(height * (row + 0.04)))
        for row in (entry_row, exit_row)
    ]


def floor_bands(image, entry_row=ENTRY_ROW, exit_row=EXIT_ROW):
    return inspect_floor(image, entry_row, exit_row)[0]


def inspect_floor(image, entry_row=ENTRY_ROW, exit_row=EXIT_ROW):
    """Return the band readings and the red mask for their shared region."""
    boxes = band_boxes(*image.shape[:2], entry_row, exit_row)
    left, top, right, _ = boxes[0]
    bottom = boxes[1][3]
    if min(image.shape[:2]) < 50:
        bands = [FloorBand(box, 0.0, "uncertain") for box in boxes]
        return bands, np.zeros((bottom - top, right - left), dtype=np.uint8)
    hsv = cv2.cvtColor(image[top:bottom, left:right], cv2.COLOR_BGR2HSV)
    red = cv2.bitwise_or(
        cv2.inRange(hsv, (0, 90, 45), (10, 255, 255)),
        cv2.inRange(hsv, (170, 90, 45), (179, 255, 255)),
    )
    red = cv2.morphologyEx(red, cv2.MORPH_OPEN, np.ones((3, 3), dtype=np.uint8))

    bands = []
    for box in boxes:
        first, last = box[1] - top, box[3] - top
        band = red[first:last]
        value = hsv[first:last, :, 2]
        fraction = cv2.countNonZero(band) / band.size
        state = "uncertain"
        if fraction >= MIN_RED_FRACTION:
            state = "red"
        elif np.count_nonzero(value >= 30) / value.size >= 0.65:
            state = "clear"
        bands.append(FloorBand(box, fraction, state))
    return bands, red
