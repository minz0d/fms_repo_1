"""Camera handoff from a held top-entry arc to the north left turn."""
import math
from dataclasses import replace

import numpy as np

from amode_drive.geometry import apply, apply_all, compose, inverse, wrap


def divider(finder, image):
    """Return the longest continuous, narrow yellow strip in floor coordinates."""
    cv = finder.cv2
    floor = cv.warpPerspective(image, finder.hm, (finder.w, finder.h),
                               flags=cv.INTER_NEAREST)
    mask = cv.inRange(cv.cvtColor(floor, cv.COLOR_BGR2HSV), (15, 85, 110), (42, 255, 255))
    mask[~finder.floor_visible] = 0
    mask[:int((finder.X1-.57)/finder.RES)] = 0
    n, labels, stats, _ = cv.connectedComponentsWithStats(mask, 8)
    best = None
    for k in range(1, n):
        if stats[k, cv.CC_STAT_AREA] < 40:
            continue
        rows, cols = np.nonzero(labels == k)
        p = np.column_stack((finder.X1-rows*finder.RES, finder.Y1-cols*finder.RES))
        mid = p.mean(axis=0)
        d = p-mid
        u, v = np.linalg.eigh(d.T @ d)[1][:, -1]
        if u < 0:
            u, v = -u, -v
        if u < .68:
            continue
        along = np.sort(d @ (u, v))
        length = float(along[-1]-along[0])
        width = float(np.ptp(d @ (-v, u)))
        if (length < .12 or not .005 <= width <= .036
                or np.max(np.diff(along)) > .018 or np.min(p[:, 0]) > .32):
            continue
        normal = float(mid @ (-v, u))
        if .012 < normal < .19 and (best is None or length > best[2]):
            best = (normal, math.atan2(v, u), length)
    return best


class NorthEntry:
    """A new instance per camera epoch. No old lane samples cross the handoff."""

    def __init__(self, token, start, south):
        self.token, self.start, self.south = token, start, south
        self.stamp, self.line, self.count = -math.inf, None, 0
        self.noted = False

    def observe(self, s, packet):
        item = packet.get('north_divider')
        if not item or item.get('id') != self.token:
            return None
        t = item['ns']*1e-9
        if t < self.start or not 0 <= s.t-t <= .30 or t < self.stamp:
            return None
        if t > self.stamp:
            side, angle, length = item['strip']
            # The incoming southbound lane is on the right of this divider.
            px, py, yaw = item['pose']
            yaw = wrap(yaw+angle)
            if (not all(math.isfinite(q) for q in (px, py, yaw, side, length))
                    or abs(wrap(yaw-self.south)) > math.radians(15)):
                self.line, self.count = None, 0
                return None
            x, y = apply((px, py, yaw), (0., side-.0975))
            cur = (x, y, yaw)
            if self.line is not None and t-self.stamp <= .35:
                _, shift, change = compose(inverse(self.line), cur)
                if abs(shift) <= .018 and abs(wrap(change)) <= math.radians(6):
                    self.count += 1
                else:
                    self.count = 1
            else:
                self.count = 1
            self.line, self.stamp = cur, t
        if self.count < 2 or self.line is None:
            return None
        _, off, heading = compose(inverse(self.line), s.odom)
        if abs(off) > .065 or abs(wrap(heading)) > math.radians(24):
            return None
        return self.line

    def approach(self, s, packet, driver):
        """Offer a current observation to LK5, never a replacement motor command."""
        j = driver.junction
        if (j.passed or j.path is not None or driver.held
                or getattr(driver, 'fm_retry', None) is not None):
            return s, None
        line = self.observe(s, packet)
        if line is None:
            return s, None
        age = driver.choice.age_s
        if any(p is not None and len(p) >= 3 and 0 <= s.t-t <= age
               for p, t in ((s.lane, s.lane_t), (s.edge, s.edge_t))):
            return s, None
        # Reproject the measured strip along its tangent for the short near-field
        # gap under the camera. Feed the regular edge input and its real timestamp.
        x, _, _ = compose(inverse(line), s.odom)
        path = apply_all(line, [(x+.02*i, 0.) for i in range(1, 15)])
        return replace(s, edge=path, edge_t=self.stamp), line
