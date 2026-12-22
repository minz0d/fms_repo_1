"""Single-frame white stripe measurements in camera-time base coordinates.

The turn detector uses the right solid curb or the left, outer solid stripe
of an outer lane. No map coordinates, steering commands or saved profiles.
"""
import math

import cv2
import numpy as np


def _stripes(f):
    """Trace both edges. Keep only real thin paint between two visible dark flanks."""
    mask = f.floor_white
    h, w = mask.shape
    cell = f.RES
    contours, _ = cv2.findContours(mask, cv2.RETR_LIST, cv2.CHAIN_APPROX_NONE)
    for contour in contours:
        if len(contour) * cell < .18:
            continue
        # The image-to-base transform flips orientation. OpenCV traces white
        # on the left in this base frame, for holes as well as outer borders.
        p = np.array([f.X1, f.Y1]) - (contour[:, 0, ::-1] + .5) * cell
        delta = np.roll(p, -4, axis=0) - np.roll(p, 4, axis=0)
        size = np.linalg.norm(delta, axis=1)
        tangent = delta / np.maximum(size[:, None], .001)
        normal = np.column_stack((-tangent[:, 1], tangent[:, 0]))
        probe = p[:, None, :] + normal[:, None, :] * (np.arange(-2, 10)*cell)[None, :, None]
        a = np.floor((f.X1-probe[:, :, 0])/cell).astype(int)
        b = np.floor((f.Y1-probe[:, :, 1])/cell).astype(int)
        inside = (a >= 0) & (a < h) & (b >= 0) & (b < w)
        a, b = a.clip(0, h-1), b.clip(0, w-1)
        visible = inside & f.floor_visible[a, b]
        white = mask[a, b] != 0
        width = (~white[:, 2:]).argmax(axis=1)
        rows = np.arange(len(p))
        stop = (width+3).clip(0, 11)
        ok = ((size >= 6*cell) & (width >= 2) & (width <= 7)
              & ~white[:, 0] & ~white[rows, stop]
              & np.logical_and.accumulate(visible, axis=1)[rows, stop])
        middle = p + normal * ((width-1)*cell*.5)[:, None]
        for sign, side in ((1, 'left'), (-1, 'right')):
            direct = (tangent[:, 0]-tangent[:, 1])*sign > .46
            valid = ok & direct
            if valid.sum() < 14:
                continue
            # Join one dropped edge sample, never bridge separated dashes.
            continuous = valid | (np.roll(valid, 1) & np.roll(valid, -1))
            start = int(np.argmin(continuous))
            order = (start+np.arange(len(p))*sign) % len(p)
            hits = np.flatnonzero(continuous[order])
            for chunk in np.split(hits, np.flatnonzero(np.diff(hits) > 1)+1):
                if len(chunk) < 14:
                    continue
                indices = order[chunk]
                indices = indices[valid[indices]]
                if len(indices) >= 14:
                    yield middle[indices], tangent[indices]*sign, side


def _bend(p, t, side, lane_offset):
    # A clockwise bend bows left of its directed chord. Check that the
    # underlying measured edges also rotate, independently of the circle fit.
    chord = p[-1]-p[0]
    length = np.linalg.norm(chord)
    if length < .095:
        return
    if side == 'right' and p[0, 1] > -.012:
        return  # cannot join an inside curb starting on the left of the chassis
    m = len(p)//2
    mid = p[m-2:m+3].mean(axis=0)-p[0]
    if (chord[0]*mid[1]-chord[1]*mid[0])/length < .008:
        return
    u, v = t[:4].mean(axis=0), t[-4:].mean(axis=0)
    if u[0]*v[1]-u[1]*v[0] > -.32:
        return
    local = p-p.mean(axis=0)
    offset, _, rank, _ = np.linalg.lstsq(2*local, (local**2).sum(axis=1), rcond=None)
    if rank != 2:
        return
    centre = p.mean(axis=0)+offset
    radii = np.linalg.norm(p-centre, axis=1)
    radius = float(radii.mean())
    r = radius + (lane_offset if side == 'right' else -lane_offset)
    cx, cy = map(float, centre)
    if r < .14 or r > .85 or cy >= 0 or cx > .65 or cx < -.12:
        return
    miss = abs(cy+r) if cx >= 0 else abs(math.hypot(cx, cy)-r)
    if miss > .055+.16*max(0., cx):
        return
    unit = (p-centre)/radii[:, None]
    angles = np.unwrap(np.arctan2(unit[:, 0], unit[:, 1]))
    span = float(angles[-1]-angles[0])
    if not (.41 <= span <= 1.85 and -.40 <= angles[0] < 1.05 and angles[-1] < 1.91):
        return
    if np.any(np.diff(angles) < -.06):
        return
    rms = float(np.sqrt(np.mean((radii-radius)**2)))
    if rms > .0045 or np.max(abs(radii-radius)) > .011:
        return
    if np.mean(np.abs(np.sum(unit*t, axis=1)) < .28) < .83:
        return
    # Only return the interval actually seen. No completion of the corner.
    points = centre + r*unit
    if np.min(points[:, 0]) < .055 or abs(points[0, 1]) > .15:
        return
    idx = np.unique(np.r_[np.arange(0, len(points), 2), len(points)-1])
    # Some raster runs contain doubled or receding paint centres. Do not
    # send repeated points or a reversed chord to the vehicle controller.
    idx = idx[np.r_[True, np.diff(np.maximum.accumulate(angles[idx])) > .002]]
    if len(idx) < 6:
        return
    return dict(points=points[idx].tolist(), paint=p[idx].tolist(), side=side,
                radius=r, cx=cx, cy=cy, rms=rms, span_deg=math.degrees(span),
                entry_yaw=float(-angles[0]), tangent=None, lane_offset=float(lane_offset))


def measure(finder, half_width, *, left_offset=None, outer=None):
    """Ordered live centre points along a visible strip. No inferred entry lead.

    An explicit left_offset selects a nonadjacent left boundary, e.g. when
    approaching a two-lane corner from the inside lane. The caller is
    responsible for checking the intervening divider and its own lane.
    """
    if left_offset is None:
        left_offset = half_width
    if not all(math.isfinite(v) and v > 0 for v in (half_width, left_offset)):
        return None
    fits = []
    for p, t, side in _stripes(finder):
        if outer is not None and side=='left' and len(p)>=24 and len(outer)<6:
            outer.append(p[::3].round(4).tolist())
        if len(p) < 18:
            continue
        if side == 'right' and p[0, 1] > .02:
            # On the loop the outside stripe can cross the whole image.
            # Its far end alone must not vote for an inside curb on the right.
            continue
        lane_offset = half_width if side == 'right' else left_offset
        for n in sorted({min(len(p), k) for k in (22, 32, 44, 62, 80, 104)}):
            for i in np.unique(np.r_[np.arange(0, len(p)-n, 5), len(p)-n]):
                fit = _bend(p[i:i+n], t[i:i+n], side, lane_offset)
                if fit:
                    score = fit['span_deg'] - 2000*fit['rms']
                    fits.append((score, fit))
    if not fits:
        return None
    fits.sort(key=lambda item: item[0], reverse=True)
    score, best = fits[0]
    for other_score, other in fits[1:]:
        if other_score < score-5:
            break
        if (abs(other['radius']-best['radius']) > .065 or
                math.hypot(other['cx']-best['cx'], other['cy']-best['cy']) > .085):
            return None
    return best


def mouth(finder):
    """Transverse solid edge only. Caller must independently confirm a mouth.

    'corner' is the leftmost measured point of the stripe in the visible
    interval, NOT a virtual intersection or a fitted corner centre.
    Heading in radians runs to the right along the measured edge.
    """
    matches = []
    for p, t, side in _stripes(finder):
        hits = np.flatnonzero((t[:, 1] < -.87) & (p[:, 1] < .055))
        for block in np.split(hits, np.flatnonzero(np.diff(hits) > 2)+1):
            if len(block) < 14:
                continue
            pts = p[block]
            chord = pts[-1]-pts[0]
            span = float(np.linalg.norm(chord))
            if span < .080 or pts[-1, 1] > -.10:
                continue
            mid = pts.mean(axis=0)
            _, _, vh = np.linalg.svd(pts-mid, full_matrices=False)
            if np.max(abs((pts-mid)@vh[1])) > .008:
                continue
            axis = vh[0] if vh[0, 1] < 0 else -vh[0]
            # Transverse crosswalk bars travel in packs. Check the original
            # mask too, even when neighbouring bars were only partly visible.
            offsets = np.arange(-.15, .151, finder.RES)
            strip = pts[None, :, :]+offsets[:, None, None]*vh[1]
            a = np.floor((finder.X1-strip[:, :, 0])/finder.RES).astype(int)
            b = np.floor((finder.Y1-strip[:, :, 1])/finder.RES).astype(int)
            h, w = finder.floor_white.shape
            inside = (a >= 0) & (a < h) & (b >= 0) & (b < w)
            white = inside & (finder.floor_white[a.clip(0,h-1), b.clip(0,w-1)] != 0)
            if np.any((np.abs(offsets) > .035) & (white.mean(axis=1) > .63)):
                continue
            matches.append(dict(corner=pts[0].tolist(), points=pts[::2].tolist(),
                                heading=math.atan2(axis[1],axis[0]), span_m=span))
    if not matches:
        return None
    match = max(matches, key=lambda m:m['span_m'])
    if any(abs(m['corner'][0]-match['corner'][0]) > .055 for m in matches):
        return None
    return match
