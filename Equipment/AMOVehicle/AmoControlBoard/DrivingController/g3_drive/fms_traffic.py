"""Following distance from Main Control's traffic feed (/amode/traffic).

z20 has no front-obstacle stop, and each Pinky lives in its own ROS domain, so a
robot cannot see the others. Main Control relays every other robot's board pose
(2 Hz status). Each one is moved on by its reported speed for the age of its
report and projected onto this run's planned path. A robot within LANE_M of the
path, facing the same way, between this car and REACH_M ahead, is "ahead":

- bumper gap under STOP_M: the car stops and waits (not a stall for G3);
- under SLOW_M: speed scales down from G3's 0.06 m/s to CREEP_V, keeping the
  steering curvature;
- the navigation layer does not raise the speed while anything is ahead.

With no feed for FEED_LOST_S the car keeps driving at G3's own speed (the feed
only ever slows it). Off with AMODE_FMS_FOLLOW=0.
"""

from __future__ import annotations

import json
import math
import os
from dataclasses import replace

from amode_drive.geometry import wrap

FOLLOW = os.environ.get('AMODE_FMS_FOLLOW', '1') == '1'
REACH_M = 1.2
LANE_M = 0.09
SAME_WAY = math.radians(60)
CAR_M = 0.16  # Centre to centre at bumper contact.
STOP_M = float(os.environ.get('AMODE_FMS_STOP_GAP_M', '0.12'))
SLOW_M = float(os.environ.get('AMODE_FMS_SLOW_GAP_M', '0.40'))
BASE_V, CREEP_V = 0.06, 0.02
MAX_AGE_S, FEED_LOST_S = 2.5, 1.5
KEEP = ('stuck', 'held', 'park_step', 'park_turned', 'idle', 'arrived', 'aborted')


class Traffic:
    def __init__(self, link, log, on=FOLLOW):
        self.link, self.log, self.on = link, log, on
        self.others, self.heard = [], -math.inf
        self.gap, self.who, self.waiting, self.lost = None, None, False, False

    def on_message(self, text, now):
        try:
            doc = json.loads(text)
            self.others = [
                (int(v['id']), float(v['x']), float(v['y']), float(v['yaw']),
                 float(v.get('v', 0.0)), float(v.get('age_ms', 0)) / 1000.0)
                for v in doc.get('vehicles', [])
            ]  # fmt: skip
        except (ValueError, TypeError, KeyError, AttributeError):
            return
        self.heard = now
        if self.lost:
            self.log('FMS traffic: feed back')
            self.lost = False

    def ahead(self, path, s, now):
        """(bumper gap, id) of the nearest robot ahead on the path, or None."""
        late = now - self.heard
        best = None
        for vid, x, y, yaw, v, age in self.others:
            age += late
            if age > MAX_AGE_S:
                continue
            x, y = x + v * age * math.cos(yaw), y + v * age * math.sin(yaw)
            a, off = path.project((x, y), s - 0.05, s + REACH_M)
            if abs(off) > LANE_M or a < s - 0.02:
                continue
            if abs(wrap(yaw - path.at(a)[2])) > SAME_WAY:
                continue
            gap = a - s - CAR_M
            if best is None or gap < best[0]:
                best = (gap, vid)
        return best

    def apply(self, sense, out, s):
        link, g3 = self.link, self.link.g3
        self.gap = self.who = None
        if not self.on or g3.trip is None or link.mission is None or link.run is None:
            return self.resume(out)
        now = link.now()
        if now - self.heard > FEED_LOST_S:
            if not self.lost and self.heard > -math.inf:
                self.log('FMS traffic: feed lost; driving at G3 speed')
            self.lost = self.heard > -math.inf
            return self.resume(out)
        found = self.ahead(link.run.path, s, now)
        if found is None:
            return self.resume(out)
        self.gap, self.who = found
        if out.estop or out.state in KEEP:
            return out
        if self.gap < STOP_M:
            if not self.waiting:
                self.log(
                    f'FMS traffic: stopped {self.gap:.2f} m behind vehicle {self.who}'
                )
                self.waiting = True
            g3.v = 0.0
            if getattr(g3.n, 'brain', None) is not None:
                g3.n.brain.v = 0.0
            g3.progress_at = g3.last_tick = sense.t  # Waiting is not a stall.
            if hasattr(g3, 'wait_since') and g3.wait_since is not None:
                g3.wait_since = sense.t
            return replace(out, v=0.0, w=0.0, state='fms_follow', source='traffic')
        out = self.resume(out)
        share = min(1.0, (self.gap - STOP_M) / (SLOW_M - STOP_M))
        cap = CREEP_V + (BASE_V - CREEP_V) * share
        if out.v > cap:
            k = cap / out.v
            out = replace(out, v=cap, w=out.w * k, state='fms_follow', source='traffic')
        return out

    def resume(self, out):
        if self.waiting:
            self.log('FMS traffic: way clear, going on')
            self.waiting = False
        return out

    def near(self):
        return self.gap is not None

    def status(self):
        doc = {}
        if self.gap is not None:
            doc['ahead'] = {'vehicle': self.who, 'gap_m': round(self.gap, 2)}
        if self.lost:
            doc['traffic'] = 'lost'
        return doc
