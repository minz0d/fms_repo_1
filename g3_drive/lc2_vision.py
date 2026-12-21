"""Measure lane paint from the current camera image on a calibrated floor grid."""

from __future__ import annotations

import math

VERSION = 'lc2.7'


def _runs(values):
    """Inclusive start and exclusive end of each True interval."""
    start = None
    for i, value in enumerate(values):
        if value and start is None:
            start = i
        elif not value and start is not None:
            yield start, i
            start = None
    if start is not None:
        yield start, len(values)


class SideFinder:
    """Same camera-worker interface as lc1; all geometry is in the robot frame."""

    RES = .005
    DY = .0025  # resolve narrow tape laterally between 5 mm longitudinal samples
    XA, XB = .23, .66
    Y0 = -.33
    XT = (XA + XB) / 2
    # Several dark-floor samples on each side, just beyond a narrow stripe.
    FLANK = (10, 12, 14)  # 25 to 35 mm on each side
    MATCH_CELLS = 4
    SLOPE_LIMIT = .28

    def __init__(self, ground):
        import cv2
        import numpy as np

        self.cv2, self.np = cv2, np
        from amode_live_turns import GuideFinder, _r6_live_half
        from side_from_pieces import fit_boundary

        self.fit_boundary = fit_boundary
        self.live_half_width = _r6_live_half
        self.pieces = GuideFinder(ground)
        self.to_camera = np.linalg.inv(self.pieces.hm)
        self.size = tuple(ground.size)
        self.x = np.arange(self.XA, self.XB + .5 * self.RES, self.RES)
        self.y = self.Y0 + np.arange(265) * self.DY
        xx, yy = np.meshgrid(self.x, self.y, indexing='ij')
        floor = np.stack([xx, yy, np.zeros_like(xx)], axis=-1)
        # The same source pixel map is used both for sampling and for overlay.
        # optical_to_base gives the camera's pose in base, hence the inverse here.
        rotvec = cv2.Rodrigues(ground.r.T)[0]
        uv, _ = cv2.projectPoints(floor.reshape(-1, 3), rotvec, -ground.r.T @ ground.t,
                                  ground.k, ground.dist)
        uv = uv.reshape(*xx.shape, 2).astype(np.float32)
        self.u, self.v = uv[:, :, 0].copy(), uv[:, :, 1].copy()
        depth = ((floor - ground.t) @ ground.r)[..., 2]
        self.valid = ((depth > .001) & (self.u >= 1) & (self.u < self.size[0] - 2)
                      & (self.v >= ground.horizon + 10) & (self.v < self.size[1] - 2))
        self.safe = self.valid.copy()
        self.safe[:, :max(self.FLANK)] = False
        self.safe[:, -max(self.FLANK):] = False
        for d in self.FLANK:
            self.safe &= np.roll(self.valid, d, axis=1) & np.roll(self.valid, -d, axis=1)
        self.slopes = np.linspace(-self.SLOPE_LIMIT, self.SLOPE_LIMIT, 29)
        self.colours = {'dashed': (0, 220, 0), 'solid': (0, 0, 255), 'unknown': (155, 155, 155)}

    def _observations(self, img):
        """Extract narrow rows of locally brighter, low-saturation paint."""
        np, cv2 = self.np, self.cv2
        samples = cv2.remap(img, self.u, self.v, cv2.INTER_LINEAR)
        # Luminance distinguishes broad floor reflection from narrow paint.
        # A neutral stripe can have the same colour cast as the room's light.
        value = cv2.cvtColor(samples, cv2.COLOR_BGR2GRAY).astype(np.float32)
        value = cv2.GaussianBlur(value, (3, 1), 0)
        saturation = cv2.cvtColor(samples, cv2.COLOR_BGR2HSV)[:, :, 1]
        left = np.median([np.roll(value, d, axis=1) for d in self.FLANK], axis=0)
        right = np.median([np.roll(value, -d, axis=1) for d in self.FLANK], axis=0)
        background = np.maximum(left, right)
        contrast = value - background
        threshold = np.maximum(13., .115 * background)
        ridge = self.safe & (saturation <= 90) & (contrast >= threshold)
        # A reflection can put the two flanks at different brightnesses. A
        # floor sample can lie anywhere between them. The separate gap test
        # also needs a sustained drop relative to the two actual tape runs.
        floor = .5 * (left + right)
        noise = np.maximum(9., .085 * floor)
        floor_match = (self.safe & (value >= np.minimum(left, right) - noise)
                       & (value <= background + noise) & (contrast < threshold))

        rows, cols = [], []
        for row, pixels in enumerate(ridge):
            for lo, hi in _runs(pixels):
                if not 2 <= hi - lo <= 15:
                    continue
                weights = contrast[row, lo:hi]
                centre = lo + int(round(float(np.average(np.arange(hi - lo), weights=weights))))
                rows.append(row)
                cols.append(centre)
        return (np.asarray(rows, dtype=int), np.asarray(cols, dtype=int),
                floor_match, value, contrast)

    def _line_candidates(self, rows, cols, sign):
        """Vote using row centres rather than the area of bright surfaces."""
        np = self.np
        if not rows.size:
            return []
        x, y = self.x[rows] - self.XT, self.y[cols]
        strongest = []
        for slope in self.slopes:
            intercept = np.rint((y - slope * x - self.Y0) / self.DY).astype(int)
            votes = np.bincount(np.clip(intercept, 0, len(self.y) - 1), minlength=len(self.y))
            votes = np.convolve(votes, [1, 1, 1, 1, 1], 'same')
            for i in np.flatnonzero((sign * self.y >= .035) & (sign * self.y <= .22) & (votes >= 8)):
                if votes[i] >= votes[i - 1] and votes[i] > votes[i + 1]:
                    strongest.append((int(votes[i]), slope, self.y[i]))
        candidates = []
        for _, slope, offset in sorted(strongest, reverse=True):
            if any(abs(offset - y0) < .012 and abs(slope - m) < .09 for m, y0 in candidates):
                continue
            support = np.abs(y - offset - slope * x) <= self.MATCH_CELLS * self.DY
            if np.unique(rows[support]).size < 8 or np.ptp(x[support]) < .10:
                continue
            # Refine the estimate using current paint and discard lateral outliers.
            design = np.column_stack([x[support], np.ones(int(support.sum()))])
            slope, offset = np.linalg.lstsq(design, y[support], rcond=None)[0]
            if abs(slope) <= self.SLOPE_LIMIT and .035 <= sign * offset <= .22:
                candidates.append((float(slope), float(offset)))
        return sorted(candidates, key=lambda line: abs(line[1]))

    def _continuous_paint(self, rows, cols, gap, values, contrast, slope, offset,
                          anchor_trace=False):
        np = self.np
        col_at = np.rint((offset + slope * (self.x - self.XT) - self.Y0) / self.DY).astype(int)
        row_at = np.arange(len(col_at))
        margin = self.MATCH_CELLS
        if col_at.min() < margin or col_at.max() >= len(self.y) - margin:
            return None
        valid = self.safe[row_at, col_at]
        hits = np.abs(cols - col_at[rows]) <= margin
        # Choose one measured centre per row, closest to the fitted line.
        selected = {}
        for r, c in zip(rows[hits], cols[hits]):
            if r not in selected or abs(c - col_at[r]) < abs(selected[r] - col_at[r]):
                selected[r] = c
        if len(selected) < 8:
            return None
        paint = np.zeros(len(col_at), bool)
        matched_rows = np.array(sorted(selected))
        matched_cols = np.array([selected[r] for r in matched_rows])
        paint[matched_rows] = True
        # A measured centre can be a few columns from the fitted centre. Those
        # directly sampled rows also belong in the observable denominator.
        valid = valid | paint
        # Ignore isolated flashes. An occasional missing sample inside a bright
        # run can be bridged only if the pixel was observed and is not dark.
        width = np.arange(-margin, margin + 1)
        band = col_at[:, None] + width
        rband = row_at[:, None]
        # Narrow-sample recovery along a fitted stripe: only bridge one row
        # between two matched paint samples when the centre is still visibly
        # brighter than both flanks. A true dark break is never bridged.
        signal = np.max(contrast[rband, band], axis=1)
        continuity = paint.copy()
        continuity[1:-1] |= (paint[:-2] & paint[2:] & valid[1:-1] & (signal[1:-1] >= 8.))
        intervals = [(a, b) for a, b in _runs(continuity) if b - a >= 3]
        if not intervals:
            return None

        covered = sum(b - a for a, b in intervals)
        longest = max(b - a for a, b in intervals)
        cov = covered / max(1, valid.sum())
        # Test the same strip between each *particular* pair of paint runs.
        # Compare against tape samples on either side of the gap, so distant
        # tape in shade does not set the reference for a near, bright floor.
        # Following two measured anchors fixes the centre of the gap to a
        # narrow strip. The wider search margin also includes unrelated floor.
        sample_band = col_at[:, None] + np.arange(-1, 2) if anchor_trace else band
        floor_visible = valid & (np.mean(gap[rband, sample_band], axis=1) >= 2/3)
        band_bright = np.percentile(values[rband, sample_band], 80, axis=1)
        gaps = []
        for (a, b), (c, d) in zip(intervals, intervals[1:]):
            if c <= b:
                continue
            left_rows = matched_rows[(a <= matched_rows) & (matched_rows < b)]
            right_rows = matched_rows[(c <= matched_rows) & (matched_rows < d)]
            w1 = np.median([values[r, selected[r]] for r in left_rows])
            w2 = np.median([values[r, selected[r]] for r in right_rows])
            expected = np.linspace(w1, w2, c-b+2)[1:-1]
            dark = floor_visible[b:c] & (band_bright[b:c] < expected - 11.) & ~paint[b:c]
            n_dark = max((end - start for start, end in _runs(dark)), default=0)
            gaps.append(n_dark)
        kind = 'unknown'
        if valid.sum() >= math.ceil(.65 * len(valid)):
            if cov >= .80 and len(intervals) <= 2 and not any(n >= 3 for n in gaps):
                kind = 'solid'
        # Report only actual paint sample pixels. Never draw the fitted centreline
        # through a gap in the same colour as a positive measurement.
        first, last = intervals[0][0], intervals[-1][1] - 1
        shown = [(int(round(self.u[r, c])), int(round(self.v[r, c])))
                 for r, c in zip(matched_rows, matched_cols) if r % 2 == 0]
        # Strict runs of actual measured centres, excluding bridged holes. Save
        # the longitudinal interval where the candidate is on its claimed side.
        # A fitted line can be on the right at XT and near/cross the robot's
        # centreline within the actual shared observation.
        side_hits = np.zeros(len(col_at), bool)
        sign = 1 if offset > 0 else -1
        side_hits[matched_rows] = sign * self.y[matched_cols] >= .035
        support = [(round(float(self.x[a]), 4), round(float(self.x[b - 1]), 4))
                   for a, b in _runs(side_hits) if b - a >= 3]
        return {'kind': kind, 'y': round(offset, 4), 'slope': round(slope, 3),
                'paint_runs': support,
                'run_ranges': [[round(float(self.x[a]), 4), round(float(self.x[b - 1]), 4)]
                               for a, b in intervals],
                'gap_rows_each': gaps,
                'cov': round(float(cov), 2), 'runs': len(intervals),
                'longest': round(longest * self.RES, 3), 'gap_rows': max(gaps, default=0),
                'x_min': round(float(self.x[first]), 4),
                'x_max': round(float(self.x[last]), 4), 'pixels': shown}

    def _nearest_paint(self, observations, sign):
        rows, cols, floor, values, contrast = observations
        candidates = []
        for slope, offset in self._line_candidates(rows, cols, sign):
            line = self._continuous_paint(rows, cols, floor, values, contrast, slope, offset)
            if line is not None:
                candidates.append(line)
        if not candidates:
            return None
        solids = [line for line in candidates if line['kind'] == 'solid']
        credible = [line for line in candidates if self._substantial(line)]
        choices = solids or credible or candidates
        near = min(abs(line['y']) for line in choices)
        selected = max((line for line in choices if abs(line['y']) <= near + self.MATCH_CELLS*self.DY),
                       key=lambda line: line['cov'])
        # Carry alternative candidates internally until the actual dash proposal
        # is known. Remove this field before sending the selected line via ROS.
        return dict(selected, _alternatives=[line for line in credible if line is not selected])

    @staticmethod
    def _substantial(line):
        return line['kind'] == 'solid' or (line['cov'] >= .25 and line['longest'] >= .055)

    def _pixels(self, centres):
        if not len(centres):
            return []
        np = self.np
        xy = np.asarray(centres, dtype=np.float32).reshape(-1, 2)
        g = self.pieces
        grid = np.column_stack(((g.Y1 - xy[:, 1]) / g.RES - .5, (g.X1 - xy[:, 0]) / g.RES - .5))
        image_xy = self.cv2.perspectiveTransform(grid.reshape(-1, 1, 2), self.to_camera)
        return [(int(round(float(u))), int(round(float(v)))) for u, v in image_xy.reshape(-1, 2)
                if 0 <= u < self.size[0] and 0 <= v < self.size[1]]

    def _component_extents(self, shapes, points):
        """Recover extents only for components whose raster centroid agrees with GuideFinder."""
        np, g = self.np, self.pieces
        extents = [None] * len(shapes)
        if not len(shapes) or not len(points):
            return extents
        rr = np.rint((g.X1 - points[:, 0]) / g.RES - .5).astype(int)
        cc = np.rint((g.Y1 - points[:, 1]) / g.RES - .5).astype(int)
        occupied = np.zeros((g.h, g.w), dtype=np.uint8)
        occupied[rr, cc] = 1
        _, _, stats, centres = self.cv2.connectedComponentsWithStats(occupied, connectivity=8)
        # Original undownsampled components have exactly the same centroid. If
        # decimation breaks one up, decline short-gap evidence for that mark.
        boxes = {}
        for stat, (col, row) in zip(stats[1:], centres[1:]):
            x, y = g.X1 - (row + .5) * g.RES, g.Y1 - (col + .5) * g.RES
            top, height = int(stat[1]), int(stat[3])
            boxes[round(x, 7), round(y, 7)] = (g.X1 - (top + height) * g.RES, g.X1 - top * g.RES)
        for i, (x, y, _, _) in enumerate(shapes):
            extents[i] = boxes.get((round(x, 7), round(y, 7)))
        return extents

    def _visible_gap(self, shapes, extents, img, i, j):
        """Check actual tape and floor pixels in the junction detector's projection."""
        np, cv2, g = self.np, self.cv2, self.pieces
        x1, y1 = shapes[i][:2]
        x2, y2 = shapes[j][:2]
        start, stop = extents[i][1], extents[j][0]
        if x2 <= x1 or stop <= start:
            return False, 'invalid gap extent'
        # Check the centres of every whole BEV cell between the component edges.
        count = int(round((stop - start) / g.RES))
        if count < 3:
            return False, 'gap shorter than 3 cells'
        gap_x = start + (np.arange(count) + .5) * g.RES
        xs = np.concatenate(([x1, x2], gap_x))
        ys = np.interp(xs, [x1, x2], [y1, y2])
        # Three points across the stripe and independent near-floor samples on each side.
        offsets = np.array([-.0025, 0., .0025, -.025, -.030, -.035, .025, .030, .035,
                            -.0125, -.015, -.0175, .0125, .015, .0175])
        col = (g.Y1 - (ys[:, None] + offsets)) / g.RES - .5
        row = np.broadcast_to((g.X1 - xs[:, None]) / g.RES - .5, col.shape)
        grid = np.stack((col, row), axis=-1).astype(np.float32)
        uv = cv2.perspectiveTransform(grid, self.to_camera)
        u, v = uv[:, :, 0], uv[:, :, 1]
        height, width = img.shape[:2]
        visible = ((u >= 1) & (u < width - 2)
                   & (v >= g.horizon + 10) & (v < height - 2))
        samples = cv2.remap(img, u.copy(), v.copy(), cv2.INTER_LINEAR)
        value = cv2.cvtColor(samples, cv2.COLOR_BGR2GRAY).astype(float)
        hsv = cv2.cvtColor(samples[:2, :3], cv2.COLOR_BGR2HSV)

        # Anchors already belong to accepted junction marks. Only the visible
        # paint itself is needed here; a flank may legitimately be off-camera.
        tape = visible[:2, :3] & (hsv[:, :, 1] < 60) & (hsv[:, :, 2] > 170)
        if np.any(tape.sum(axis=1) < 2):
            return False, 'tape anchor unconfirmed'
        anchors = [np.median(value[k, :3][tape[k]]) for k in range(2)]
        expected = np.interp(gap_x, [x1, x2], anchors)

        # A nearby sample may fall on wide tape. Use it as a reference only
        # when the same offset is visibly outside the bright paint at every
        # anchor where it can be measured, with at least one visible anchor.
        close_sides = (slice(9, 12), slice(12, 15))
        close_valid = []
        for side in close_sides:
            seen = visible[:2, side]
            below_tape = value[:2, side] < np.asarray(anchors)[:, None] - 15.
            close_valid.append(seen.any(axis=0) & ((~seen) | below_tape).all(axis=0))

        visible_rows = contrast_rows = floor_rows = 0
        previous = False
        for n, white in enumerate(expected, start=2):
            centre = visible[n, :3]
            flanks = []
            for side, qualified in zip(close_sides, close_valid):
                ok = visible[n, side] & qualified
                if np.count_nonzero(ok) >= 2:
                    flanks.append(float(np.median(value[n, side][ok])))
            if len(flanks) != 2:
                # Close evidence must bracket the stripe; otherwise fall back
                # to the original wide references that are actually on screen.
                flanks.clear()
                for side in (slice(3, 6), slice(6, 9)):
                    ok = visible[n, side]
                    if np.count_nonzero(ok) >= 2:
                        flanks.append(float(np.median(value[n, side][ok])))
            if not flanks or np.count_nonzero(centre) < 2:
                previous = False
                continue
            visible_rows += 1
            # A single visible flank is sufficient only when the gap also
            # matches that local floor and contrasts with the real tape.
            floor = float(np.mean(flanks))
            mid = value[n, :3][centre]
            dark = mid < white - 11.
            noise = max(9., .085 * floor)
            matches = (mid >= min(flanks) - noise) & (mid <= max(flanks) + noise)
            contrast_rows += int(np.count_nonzero(dark) >= 2)
            confirmed = np.count_nonzero(dark & matches) >= 2
            floor_rows += int(confirmed)
            if previous and confirmed:
                return True, 'visible floor gap'
            previous = confirmed
        if visible_rows < 2:
            return False, 'gap floor outside view'
        if contrast_rows < 2:
            return False, 'gap/tape contrast too low'
        if floor_rows < 2:
            return False, 'gap differs from flank floor'
        return False, 'floor samples not consecutive'


    def _add_piece_support(self, line, shapes, points, extents):
        """Extend the span of centres only with actual accepted r6b floor pixels near those centres."""
        np = self.np
        marks = np.asarray(shapes, dtype=float)
        centres = marks[:, :2]
        for idx in line['members']:
            if extents[idx] is not None:
                lo, hi = extents[idx]
                line['x_min'] = min(line['x_min'], lo)
                line['x_max'] = max(line['x_max'], hi)
                continue
            centre = centres[idx]
            unit = marks[idx, 2:]
            diff = points - centre
            along = diff @ unit
            across = diff[:, 1] * unit[0] - diff[:, 0] * unit[1]
            hit = points[(np.abs(along) <= .04) & (np.abs(across) <= .015)]
            if not len(hit):
                continue
            # Exclude pixels closer to a different component, even if its major axis is similar.
            neighbours = centres[np.linalg.norm(centres - centre, axis=1) < .10]
            own = np.sum((hit - centre) ** 2, axis=1)
            nearest = np.min(np.sum((hit[:, None] - neighbours) ** 2, axis=2), axis=1)
            hit = hit[own <= nearest + 1e-12]
            if len(hit):
                line['x_min'] = min(line['x_min'], float(np.min(hit[:, 0])))
                line['x_max'] = max(line['x_max'], float(np.max(hit[:, 0])))
        line['pixels'] = self._pixels(centres[line['members']])
        line['piece_count'] = len(line['members'])

    def _y_at(self, line, x):
        return line['y'] + line['slope'] * (x - self.XT)

    def _select_side(self, shapes, points, paint, sign, extents, visible_gap):
        alternatives = [] if paint is None else paint.pop('_alternatives', [])
        proposal, reason = self.fit_boundary(shapes, sign, self.XT, extents, visible_gap)

        def persistent_inner_line(candidate, boundary, minimum):
            # Check only a directly observed continuous run on the claimed side,
            # inside the forward interval actually occupied by the boundary.
            for start, end in candidate['paint_runs']:
                lo = max(start, boundary['x_min'])
                hi = min(end, boundary['x_max'])
                if hi - lo + 1e-8 < minimum:
                    continue
                if all(sign * (self._y_at(boundary, x) - self._y_at(candidate, x)) > .025
                       for x in (lo, hi)):
                    return True
            return False

        if proposal is None:
            if paint is None:
                return {'kind': 'unknown', 'reason': reason}
            if paint['kind'] == 'solid':
                for line in alternatives:
                    if (line['kind'] == 'unknown' and abs(line['slope'] - paint['slope']) <= .14
                            and persistent_inner_line(line, paint, .10)):
                        line['reason'] = 'persistent paint inside solid'
                        return line
                paint['reason'] = 'continuous paint'
            else:
                paint['reason'] = reason
            return paint

        self._add_piece_support(proposal, shapes, points, extents)
        candidates = ([] if paint is None else [paint]) + alternatives
        for line in candidates:
            if line['kind'] != 'solid':
                continue
            lo = max(line['x_min'], proposal['x_min'])
            hi = min(line['x_max'], proposal['x_max'])
            probes = (lo, hi) if hi >= lo else (self.XT,)
            if any(sign * (self._y_at(line, x) - self._y_at(proposal, x)) <= .02 for x in probes):
                line['reason'] = 'solid at or inside pieces'
                return line
        for line in candidates:
            if self._substantial(line) and persistent_inner_line(line, proposal, .04):
                line['reason'] = 'closer measured paint run'
                return line
        proposal['reason'] = reason
        return proposal

    def _follow_visible_paint(self, line, shapes, observations):
        """Measure more of an already classified row on the same frame."""
        paint = self._continuous_paint(*observations, line['slope'], line['y'], anchor_trace=True)
        if not paint:
            return
        marks = [shapes[index][0] for index in line['members']]
        runs = paint['run_ranges']
        anchors = [i for i, (a, b) in enumerate(runs)
                   if any(a - self.RES <= x <= b + self.RES for x in marks)
                   and b - a <= .075]
        if not anchors:
            return
        anchor = max(anchors)
        limit = max(marks) + .15
        trace = []
        for i in range(anchor + 1, len(runs)):
            a, b = runs[i]
            if (b > limit or b - a > .075 or a - runs[i-1][1] > .09
                    or paint['gap_rows_each'][i-1] < 2):
                break
            trace.append((a, b))
        if not trace or trace[-1][1] <= line['x_max']:
            return
        # Keep the fitted heading from the junction marks. Extend the measured
        # interval only as far as paint we found beyond those marks.
        line['x_max'] = trace[-1][1]
        line['extra_runs'] = len(trace)
        rows, cols = observations[:2]
        for a, b in trace:
            selected = ((self.x[rows] >= a - 1e-6) & (self.x[rows] <= b + 1e-6)
                        & (abs(self.y[cols] - self._y_at(line, self.x[rows])) <= .01))
            line['pixels'].extend((int(round(self.u[r, c])), int(round(self.v[r, c])))
                                  for r, c in zip(rows[selected], cols[selected]) if r % 2 == 0)

    def _lane_pair(self, left, right):
        if not all(line['kind'] in ('dashed', 'solid') for line in (left, right)):
            return None, 'opposite boundary unconfirmed'
        lo = max(left['x_min'], right['x_min'])
        hi = min(left['x_max'], right['x_max'])
        if hi - lo < .08:
            return None, 'insufficient shared view'
        # Allow one BEV cell of differential endpoint error on short shared
        # measurements, only when an extra paint run confirms the dashed row.
        observed_extra = left.get('extra_runs', 0) or right.get('extra_runs', 0)
        tolerance = min(.035, self.pieces.RES / (hi - lo)) if observed_extra else 0.
        if abs(left['slope'] - right['slope']) > .14 + tolerance:
            return None, 'boundary headings disagree'
        slope = .5 * (left['slope'] + right['slope'])
        for x in (lo, hi):
            normal_width = (self._y_at(left, x) - self._y_at(right, x)) / math.hypot(1., slope)
            if not .12 <= normal_width <= .32:
                return None, 'boundary separation'
        yl, yr = self._y_at(left, 0.), self._y_at(right, 0.)
        if not yr < 0 < yl or abs((yl + yr) * .5) > .23 * (yl - yr):
            return None, 'lane pair off centre'
        width = (left['y'] - right['y']) / math.hypot(1., slope)
        return (slope, width), ''

    def _supported_by_live_width(self, line, sign):
        # If the opposite marking drops out, corroborate the nearest row against the
        # independently measured V6 width. The controller still checks its camera lane.
        if line['piece_count'] < 3:
            return False
        try:
            half, count = self.live_half_width(max_age=.4)
        except RuntimeError:
            return False  # A new V6 width sample arrived during the snapshot.
        if half is None or count < 5 or not .12 <= 2. * half <= .32:
            return False
        side_distance = sign * self._y_at(line, 0.) / math.hypot(1., line['slope'])
        return abs(side_distance - half) <= .30 * half

    def find(self, img):
        result = {'left': {'kind': 'none'}, 'right': {'kind': 'none'}, 'reference_x': self.XT,
                  'piece_pixels': [], 'raw_pieces': 0, 'n': 0}
        if img.shape[:2] != (self.size[1], self.size[0]):
            result['why'] = 'image/calibration size mismatch'
            return result
        # Use exactly the deployed intersection extractor. Its components and principal axes
        # are measured in the robot frame. Only their association with a lane is specific to VLC.
        points = self.pieces.dash_points(img)
        shapes = self.pieces.dash_shapes
        result['raw_pieces'] = len(shapes)
        result['piece_pixels'] = self._pixels([s[:2] for s in shapes])
        observations = self._observations(img)
        result['n'] = int(observations[0].size)
        # Preserve current measurements BEFORE assigning them to the left or
        # right of the chassis. A divider can cross the optical axis mid-shift.
        # Keep the ROS payload bounded and discard a cluttered set as a whole.
        if len(shapes) <= 64:
            result['shift_dashes'] = [[round(float(v), 5) for v in p] for p in shapes]
        # Narrow, high-contrast ridge centres on the calibrated ground grid.
        # One row per cm is sufficient to verify an uninterrupted outer stripe.
        rows, cols = observations[:2]
        keep = rows % 2 == 0
        if self.np.count_nonzero(keep) <= 192:
            result['shift_ridges'] = self.np.column_stack(
                (self.x[rows[keep]], self.y[cols[keep]])).round(5).tolist()
        extents = self._component_extents(shapes, points)
        def visible_gap(i, j):
            return self._visible_gap(shapes, extents, img, i, j)
        for name, sign in (('left', 1), ('right', -1)):
            paint = self._nearest_paint(observations, sign)
            result[name] = self._select_side(shapes, points, paint, sign, extents, visible_gap)
            if result[name]['kind'] == 'dashed':
                self._follow_visible_paint(result[name], shapes, observations)
        pair, reason = self._lane_pair(result['left'], result['right'])
        if pair is not None:
            result['slope'], width = pair
            result['width'] = round(width, 4)
        else:
            for name, sign in (('left', 1), ('right', -1)):
                line = result[name]
                if line['kind'] != 'dashed':
                    continue
                if reason == 'opposite boundary unconfirmed' and self._supported_by_live_width(line, sign):
                    line['reason'] = 'live V6 width agrees'
                else:
                    line['kind'], line['reason'] = 'unknown', reason
        return result

    def draw(self, img, result):
        cv2 = self.cv2
        image = img.copy()
        for px in result['piece_pixels']:
            cv2.circle(image, px, 5, (255, 220, 0), 1)
        labels = [f"{VERSION}  junction pieces: {result['raw_pieces']}"]
        for name in ('left', 'right'):
            line = result[name]
            kind = line['kind']
            for px in line.get('pixels', ()):
                cv2.circle(image, px, 3, self.colours.get(kind, (155, 155, 155)), -1)
            pieces = line.get('piece_count', 0)
            reason = line.get('reason', '')
            detail = f'{pieces} pcs  {reason}' if pieces else reason
            labels.append(f'{name[0].upper()}: {kind}  {detail}')
        if 'width' in result:
            labels.append(f"lane width {result['width']*1000:.0f} mm")
        elif 'why' in result:
            labels.append(result['why'])
        for i, label in enumerate(labels):
            pos = (10, 100 + 23 * i)
            cv2.putText(image, label, pos, cv2.FONT_HERSHEY_SIMPLEX, .55, (0, 0, 0), 3)
            cv2.putText(image, label, pos, cv2.FONT_HERSHEY_SIMPLEX, .55, (255, 255, 255), 1)
        return image
