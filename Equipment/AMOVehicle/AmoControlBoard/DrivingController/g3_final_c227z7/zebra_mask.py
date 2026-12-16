"""lc2.13: blank crosswalk / school-zone zebra bars in every camera frame (vision only).

A zebra is a pack of >= 3 solid white bars of similar size and direction lying SIDE BY
SIDE (offset across their long axis, regular spacing). Lane dashes, guide dashes and
the loop centre line are collinear (offset along the long axis) and stop lines are
single, so they are kept. Found in each frame from the image itself, never the map.
AMODE_ZEBRA_MASK=0 turns it off.
"""
import math
import os

import cv2
import numpy as np

ON = os.environ.get('AMODE_ZEBRA_MASK', '1') == '1'
FLOOR_FROM = float(os.environ.get('AMODE_ZEBRA_FLOOR_FROM', '0.30'))  # image share above: not floor


def _bars(white):
    out = []
    contours, _ = cv2.findContours(white, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    for c in contours:
        area = cv2.contourArea(c)
        if area < 30 or area > 9000:
            continue
        (cx, cy), (w, h), ang = cv2.minAreaRect(c)
        L, S = max(w, h), min(w, h)
        if S < 2 or not 1.8 <= L / S <= 9 or area < .6 * L * S:
            continue
        a = math.radians(ang if w >= h else ang + 90)
        out.append((np.array([cx, cy]), np.array([math.cos(a), math.sin(a)]), L, S, c))
    return out


def _rows(bars_rect):
    """Perspective view: bars of one crosswalk sit at the same image height, side by side."""
    n = len(bars_rect)
    nb = [[] for _ in range(n)]
    for i in range(n):
        xi, yi, wi, hi, _ = bars_rect[i]
        for j in range(i + 1, n):
            xj, yj, wj, hj, _ = bars_rect[j]
            if abs((yi + hi / 2) - (yj + hj / 2)) > .35 * max(hi, hj):
                continue
            if not (.6 <= wj / wi <= 1.65 and .6 <= hj / hi <= 1.65):
                continue
            gap = abs((xi + wi / 2) - (xj + wj / 2)) - .5 * (wi + wj)
            if .15 * min(wi, wj) <= gap <= 2.2 * max(wi, wj):
                nb[i].append(j)
                nb[j].append(i)
    out, seen = [], set()
    for i in range(n):
        if i in seen or not nb[i]:
            continue
        group, stack = [], [i]
        seen.add(i)
        while stack:
            k = stack.pop()
            group.append(k)
            for m in nb[k]:
                if m not in seen:
                    seen.add(m)
                    stack.append(m)
        if len(group) >= 3:
            out += [bars_rect[k][4] for k in group]
    return out


def find(img):
    """Contours of zebra bars in this frame."""
    h = img.shape[0]
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    white = ((hsv[:, :, 1] < 70) & (hsv[:, :, 2] > 160)).astype(np.uint8) * 255
    white[: int(h * FLOOR_FROM)] = 0
    bars = _bars(white)
    # Perspective rows: solid blobs, not thin (a dashed line seen across has h/w < 0.3).
    rect = []
    contours, _ = cv2.findContours(white, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    for c in contours:
        area = cv2.contourArea(c)
        x, y, w, hh = cv2.boundingRect(c)
        if 60 <= area <= 12000 and w >= 6 and hh >= 4 and hh >= .3 * w and area >= .45 * w * hh:
            rect.append((x, y, w, hh, c))
    row_bars = _rows(rect)
    n = len(bars)
    nb = [[] for _ in range(n)]
    for i in range(n):
        ci, ui, Li, Si, _ = bars[i]
        for j in range(i + 1, n):
            cj, uj, Lj, Sj, _ = bars[j]
            if abs(float(ui @ uj)) < math.cos(math.radians(14)) or not .55 <= Lj / Li <= 1.8:
                continue
            d = cj - ci
            along = abs(float(d @ ui))
            across = abs(float(d[0] * ui[1] - d[1] * ui[0]))
            s = .5 * (Si + Sj)
            if along < .45 * min(Li, Lj) and 1.3 * s <= across <= 4.5 * s:
                nb[i].append(j)
                nb[j].append(i)
    seen, zebra = set(), []
    for i in range(n):
        if i in seen or not nb[i]:
            continue
        group, stack = [], [i]
        seen.add(i)
        while stack:
            k = stack.pop()
            group.append(k)
            for m in nb[k]:
                if m not in seen:
                    seen.add(m)
                    stack.append(m)
        if len(group) >= 3:
            zebra += [bars[k][4] for k in group]
    return zebra + row_bars


def blank(img):
    """Paint zebra bars dark in place. Returns how many bars were removed."""
    if not ON:
        return 0
    try:
        bars = find(img)
    except Exception:  # noqa: BLE001  never drop a camera frame over this
        return 0
    if bars:
        mask = np.zeros(img.shape[:2], np.uint8)
        cv2.drawContours(mask, bars, -1, 255, -1)
        mask = cv2.dilate(mask, np.ones((5, 5), np.uint8))
        img[mask > 0] = (20, 20, 20)
    return len(bars)
