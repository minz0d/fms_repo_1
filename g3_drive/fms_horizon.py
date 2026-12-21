"""Navigation layer for the G3 camera driver (an "electronic horizon").

The camera drives; the map only tells it what is coming, as a car's navigation
does. From the run's planned path (Main Control's route on the lane map) and the
car's place on it (AMCL when settled, else the distance driven) it gives:

- the events ahead: corners (direction, angle, radius), junctions (turn), merges,
  the depot, unpainted gaps and the destination, with their distances;
- a speed advice: AMODE_FMS_VMAX on clear straights, braking (AMODE_FMS_DECEL) to
  G3's own 0.06 m/s by 0.35 m before every event, so corners, junctions and
  stops are always reached at the controller's tested speed. VMAX defaults to
  0.06: no change unless set. Applied only on straight and final stages;
- the time to the destination at that speed profile;
- a map check of the camera lane: the camera's lane centre against the map's,
  through the AMCL pose; a lasting disagreement over 5 cm is logged (camera on
  the wrong line, e.g. the board edge), never acted on.

Nothing here steers: the controller reads one number, its straight speed cap.
"""

from __future__ import annotations

import math
import os

from amode_drive.geometry import compose, inverse, wrap

BASE_V = 0.06  # G3's own straight cap (g3_control.follow).
VMAX = float(os.environ.get('AMODE_FMS_VMAX', '0.06'))
DECEL = float(os.environ.get('AMODE_FMS_DECEL', '0.05'))  # m/s^2
MARGIN = 0.35  # Reach events at BASE_V this far before them.
REACH = 2.0
FAST_KINDS = ('straight', 'finish')
CHECK_M, CHECK_S = 0.05, 0.5
KINDS = {'loop_corner': 'corner', 'junction': 'junction', 'link': 'merge'}


def events_of(run, graph, gaps=()):
    """(kind, start, end, info) of every event on the run, by planned distance."""
    out = []
    for sec in run.sections:
        road = graph.lanes[sec.lane].road
        kind = KINDS.get(road, 'depot' if road == 'depot' else '')
        if not kind or sec.end - sec.start < 0.02:
            continue
        a, b = run.path.at(sec.start + 0.01)[2], run.path.at(sec.end - 0.01)[2]
        turn = wrap(b - a)
        side = 'straight' if abs(turn) < 0.3 else ('left' if turn > 0 else 'right')
        info = {'turn': side, 'deg': round(math.degrees(turn))}
        if kind == 'corner' and abs(turn) > 0.1:
            info['radius_m'] = round((sec.end - sec.start) / abs(turn), 2)
        if out and out[-1][0] == kind and abs(out[-1][2] - sec.start) < 0.01:
            out[-1] = (kind, out[-1][1], sec.end, out[-1][3])  # One event per piece.
            continue
        out.append((kind, sec.start, sec.end, info))
    out += [('gap', g[1], g[2], {'name': g[0]}) for g in gaps]
    out.append(('destination', run.path.length, run.path.length, {}))
    return sorted(out, key=lambda e: e[1])


def advice(events, s, vmax=VMAX):
    """Speed advice at planned distance s."""
    v = vmax
    for _, start, end, _ in events:
        if start - MARGIN <= s <= end:
            return min(vmax, BASE_V)
        if start - MARGIN > s:
            room = start - MARGIN - s
            v = min(v, math.sqrt(BASE_V * BASE_V + 2 * DECEL * room))
    return max(min(v, vmax), min(vmax, BASE_V))


def eta(events, s, length, vmax=VMAX, step=0.05):
    t, x = 0.0, s
    while x < length:
        t += step / max(0.03, advice(events, x, vmax))
        x += step
    return t


def ahead(events, s, reach=REACH):
    return [
        dict(kind=k, in_m=round(max(0.0, a - s), 2), **info)
        for k, a, b, info in events
        if b >= s and a - s <= reach
    ]


class Navigator:
    def __init__(self, link, live, log, vmax=VMAX):
        self.link, self.live, self.log, self.vmax = link, live, log, vmax
        self.events, self.s, self.v = [], 0.0, BASE_V
        self.disagree_since, self.cam_off = None, None

    def reset(self):
        run, g3 = self.link.run, self.link.g3
        self.events = events_of(run, g3.g, self.link.gaps) if run else []
        self.disagree_since = self.cam_off = None
        if run is not None:
            self.log(
                'FMS nav: ' + ', '.join(f'{k} at {a:.2f} m' for k, a, *_ in self.events)
            )

    def place(self):
        err = getattr(self.link.assist, 'err', None)
        return err[0] if err else self.link.s(self.link.g3.d)

    def apply(self, sense, out):
        link, g3 = self.link, self.link.g3
        if g3.trip is None or link.mission is None or not self.events:
            self.speed(None)
            return out
        self.s = self.place()
        self.check_camera(sense.t)
        kind = getattr(getattr(g3, 'task', None), 'kind', '')
        busy = getattr(link.traffic, 'near', lambda: False)()  # A robot ahead.
        fast = kind in FAST_KINDS and not out.estop and not link.paused and not busy
        self.speed(advice(self.events, self.s, self.vmax) if fast else None)
        return out

    def speed(self, v):
        """Give the controller its straight speed cap (None: its own)."""
        g3 = self.link.g3
        g3.cap_hint = v if v is not None and v > BASE_V + 1e-6 else None
        brain = getattr(getattr(g3, 'n', None), 'brain', None)
        limits = getattr(getattr(brain, 'config', None), 'limits', None)
        if limits is not None:
            limits.v_max = max(BASE_V, g3.cap_hint or BASE_V)
        self.v = g3.cap_hint or BASE_V

    def check_camera(self, t):
        """Camera lane centre against the map's, through AMCL (log only)."""
        n, run = getattr(self.link.g3, 'n', None), self.link.run
        pts, seen_t = getattr(n, 'seen', None), getattr(n, 'seen_t', -math.inf)
        board, odom = self.live.board(self.link.now()), getattr(n, 'odom', None)
        odom = getattr(odom, 'latest', None)
        if not pts or board is None or odom is None or not self.live.settled():
            self.cam_off = None
            return
        if t - seen_t > 0.3:
            return
        frame = compose(board, inverse(odom))  # Controller odometry -> board.
        offs = []
        for p in pts:
            bx, by, _ = compose(frame, (p[0], p[1], 0.0))
            a, off = run.path.project((bx, by), self.s - 0.1, self.s + 0.5)
            if 0.03 <= a - self.s <= 0.30:
                offs.append(off)
        if len(offs) < 2:
            return
        self.cam_off = sum(offs) / len(offs)
        if abs(self.cam_off) <= CHECK_M:
            self.disagree_since = None
        elif self.disagree_since is None:
            self.disagree_since = t
        elif t - self.disagree_since >= CHECK_S:
            self.log(
                f'FMS nav: camera lane is {self.cam_off * 100:+.1f} cm from the map '
                f'lane at {self.s:.2f} m (wrong line?)'
            )
            self.disagree_since = math.inf  # Once per disagreement.

    def status(self):
        doc = {'nav_v': round(self.v, 3)}
        if self.events and self.link.run is not None:
            nxt = ahead(self.events, self.s, REACH)
            if nxt:
                doc['next'] = nxt[0]
            doc['eta_s'] = round(
                eta(self.events, self.s, self.link.run.path.length, self.vmax)
            )
        if self.cam_off is not None:
            doc['cam_vs_map_cm'] = round(self.cam_off * 100, 1)
        return doc
