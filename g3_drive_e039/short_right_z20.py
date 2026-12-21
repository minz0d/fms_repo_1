"""Short right entry survey for the two G3 station starts.

Only the current calibrated floor image supplies paint. A transverse stripe
establishes the local approach frame. The two different zebra rows constrain
its orientation and the location of the turn. The observed road-side edge
of the curved paint gives the missing corner when the other edge is cropped.
No trajectory is emitted on the strength of the crossing bars alone.
"""
import math
import numpy as np
from station_bar_z20 import stripe


def _wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def _row(points):
    """Consecutive independent blocks, ordered by the common 50 mm pitch."""
    points = sorted(points)
    best = []
    for k, p in enumerate(points):
        run = [p]
        for q in points[k+1:]:
            if .035 <= q[0] - run[-1][0] <= .065 and abs(q[1]-run[-1][1]) < .017:
                run.append(q)
        if len(run) > len(best):
            best = run
    if len(best) < 3 or (best[-1][0]-best[0][0]) < .080:
        return None
    a, b = np.array(best).T
    da = a-a.mean()
    slope = float(da @ (b-b.mean()) / (da @ da))
    if abs(slope) > .17 or np.max(abs(b-b.mean()-slope*da)) > .011:
        return None
    return slope, a, b


def _rows(f, bar):
    """Incoming bar centres and road-facing edges of the perpendicular bars."""
    bx, by, h = bar
    c, s = math.cos(h), math.sin(h)
    _, labels, stats, _ = f.cv2.connectedComponentsWithStats(
        (f.floor_visible & (f.floor_white > 0)).astype(np.uint8), 8)
    incoming, outlet = [], []
    for ident, (col, row, w, n, count) in enumerate(stats[1:], 1):
        if not (24 <= count <= 170 and max(w, n) < 28):
            continue
        i, j = np.nonzero(labels[row:row+n, col:col+w] == ident)
        px = f.X1-(row+i+.5)*f.RES-bx
        py = f.Y1-(col+j+.5)*f.RES-by
        x, y = c*px+s*py, c*py-s*px
        dx, dy = np.ptp(x)+f.RES, np.ptp(y)+f.RES
        mx, my = float((x.min()+x.max())/2), float((y.min()+y.max())/2)
        if count*f.RES**2 < .56*dx*dy:
            continue
        if (.058 <= dx <= .116 and .013 <= dy <= .043 and
                .043 <= mx <= .107 and -.127 <= my <= .237):
            incoming.append((my, mx))
        # A foreshortened block can be clipped at its far side only.
        tip = float(y.max()+.5*f.RES)
        if (.013 <= dx <= .043 and .044 <= dy <= .115 and
                .113 <= mx <= .508 and -.152 <= tip <= -.071):
            outlet.append((mx, tip))
    rows = _row(incoming), _row(outlet)
    if any(a is None for a in rows):
        return None
    (mi, yi, xi), (mo, xo, yo) = rows
    # Stripes of different crossings must actually be orthogonal.
    if (abs(mi+mo) > .157 or yi.min() > .01 or yi.max() < .015 or
            xo.min() > .265 or xo.max() < .241):
        return None
    tilt = math.atan((mo-mi)/3.)
    co, si = math.cos(tilt), math.sin(tilt)
    tangent = float(np.median(co*xi+si*yi)) - .095
    lane_y = float(np.median(co*yo-si*xo)) + .109
    if abs(lane_y) > .037 or abs(tangent+.020) > .025:
        return None
    return h+tilt, tangent, lane_y, len(yi), len(xo)


def _curve(f, bar, rows, half):
    """Search for an extended curved white edge with a dark road-side margin."""
    bx, by, _ = bar
    h, x0, y0, n_in, n_out = rows
    c, s = math.cos(h), math.sin(h)
    # These are hypotheses in the measured stripe frame, not map positions.
    dx, dy, dr = np.meshgrid(np.arange(-2,3)*.005, np.arange(-2,3)*.005,
                             np.arange(-2,3)*.005)
    dx, dy, dr = (v.ravel() for v in (dx,dy,dr))
    inner = .150+dr
    radius = inner+half
    x = x0+dx
    y = y0+dy-radius
    cx = bx+c*x-s*y
    cy = by+s*x+c*y
    angles = np.deg2rad(np.arange(8.,69.,2.))
    nx, ny = np.sin(angles-h), np.cos(angles-h)
    # The printed curb is slightly flatter near its ends. Determine the
    # white-to-dark transition from actual observed radial samples.
    nominal = inner[:,None]+.010+.009*np.sin(2*angles)
    shifts = np.arange(-4,5)*.004
    r = nominal[:,:,None]+shifts
    i = np.floor((f.X1-cx[:,None,None]-r*nx[:,None])/f.RES).astype(int)
    j = np.floor((f.Y1-cy[:,None,None]-r*ny[:,None])/f.RES).astype(int)
    height, width = f.floor_white.shape
    ok = (i>=0)&(i<height)&(j>=0)&(j<width)
    i, j = i.clip(0,height-1), j.clip(0,width-1)
    vis = ok & f.floor_visible[i,j]
    white = vis & (f.floor_white[i,j] > 0)
    dark = vis & ~white
    # At least 8 mm of visible paint and 4 mm of visible dark floor.
    # The inner flank can lie beyond the camera boundary.
    transition = (white[:,:,:-4] & white[:,:,1:-3] & white[:,:,2:-2] &
                  dark[:,:,3:-1] & dark[:,:,4:])
    supported = transition.any(axis=2)
    residual = shifts[2:-2][transition.argmax(axis=2)]+.002
    joined = supported.copy()
    joined[:,1:-1] |= supported[:,:-2] & supported[:,2:]
    length = np.zeros(len(cx),dtype=int)
    longest, last = length.copy(), length.copy()
    for k in range(len(angles)):
        length = np.where(joined[:,k],length+1,0)
        improved = length > longest
        longest[improved] = length[improved]
        last[improved] = k
    first = np.maximum(0,last-longest+1)
    ray = np.arange(len(angles))
    good = supported & (ray>=first[:,None]) & (ray<=last[:,None])
    count = good.sum(axis=1)
    rms = np.sqrt((good*residual**2).sum(axis=1)/np.maximum(1,count))
    measure = nominal+residual
    px, py = measure*nx, measure*ny
    # Reject a longitudinal stripe or disconnected transverse fragments.
    # Estimate the bend relative to the chord using supported pixels only.
    def avg(mask):
        weights = good & mask
        w = weights / np.maximum(1,weights.sum(axis=1))[:,None]
        return np.stack([(w*px).sum(axis=1), (w*py).sum(axis=1)],axis=1)
    a = avg(ray < first[:,None]+3)
    b = avg(ray > last[:,None]-3)
    m = avg(abs(ray-(first+last)[:,None]/2) <= 2)
    vx, vy = (b-a).T
    wx, wy = (m-a).T
    bow = (vx*wy-vy*wx)/np.maximum(.001,np.hypot(vx,vy))
    eligible = ((longest >= 14) & (count >= .80*longest) & (first<=8)
                & (angles[last]>=math.radians(38)) & (bow>=.0026)
                & (rms<.0057) & (abs(x+radius-.2275) <= .034)
                & (abs(y0+dy) <= .039))
    if not eligible.any():
        return None
    score = count + .25*longest - 440*rms - 130*(abs(dx)+abs(dy)+abs(dr))
    k = int(np.argmax(np.where(eligible,score,-np.inf)))
    seen = good[k]
    radial = measure[k,seen]-.010
    def samples(ds):
        return np.stack((cx[k]+ds*nx[seen],cy[k]+ds*ny[seen]),axis=1).tolist()
    edge = samples(radial)
    if len({(round(a/.005),round(b/.005)) for a,b in edge}) < 11:
        return None
    observed = float(angles[last[k]])
    # Separate the actual curb endpoint from the short interpolation to a
    # perpendicular outlet whose zebra row was seen in the same frame.
    outbound = min(math.radians(79), observed+.150/float(radius[k]))
    return dict(cx=float(cx[k]),cy=float(cy[k]),r=float(radius[k]),rms=float(rms[k]),
                mode='z20 short right curb',rail_angle=h,observed_to=observed,
                curb_span_deg=int((longest[k]-1)*2),paint=edge,
                centre=samples(radial+half),z20_outlet_to=outbound,
                z20_in_bars=n_in,z20_out_bars=n_out,z20_bow_m=float(bow[k]))


class ShortRight:
    """One independent, goal-scoped camera vote per frame, never a stored pose."""
    def __init__(self):
        self.epoch = None
        self.track = self.landmark = None
        self.reason = 'short right waiting for frame'

    def observe(self, epoch, finder, half_width, pose, seq, stamp, crossing):
        if self.epoch != epoch:
            self.epoch, self.track, self.landmark = epoch, None, None
        prev, self.track = self.track, None
        if (crossing or not epoch[0] or not pose or stamp < epoch[1]*1e-9
                or not .080 <= half_width <= .108
                or not all(math.isfinite(a) for a in (*pose,stamp))):
            self.reason = 'short right outside fresh approach'
            return None
        bar = stripe(finder)
        if not bar or not .174 <= bar[0] <= .365:
            self.reason = 'short right missing close stop stripe'
            return None
        rows = _rows(finder,bar)
        if rows is None:
            self.reason = 'short right needs both zebra rows'
            return None
        g = _curve(finder,bar,rows,half_width)
        if not g:
            self.reason = 'short right missing bowed curb'
            return None
        c,s = math.cos(pose[2]),math.sin(pose[2])
        x = float(pose[0]+c*g['cx']-s*g['cy'])
        y = float(pose[1]+s*g['cx']+c*g['cy'])
        heading = _wrap(pose[2]+g['rail_angle'])
        def agrees(ref):
            return (math.hypot(x-ref['cx_odom'],y-ref['cy_odom']) <= .023 and
                    abs(_wrap(heading-ref['entry_yaw'])) <= .075 and abs(g['r']-ref['r']) <= .014)
        if self.landmark and not agrees(self.landmark):
            self.reason = 'short right changed corner'
            return None
        pair = (prev is not None and seq == prev['seq']+1
                and .022 <= stamp-prev['t'] <= .40 and agrees(prev))
        if pair and not self.landmark:
            self.landmark = prev
        g.update(cx_odom=x,cy_odom=y,entry_yaw=heading,capture_odom=pose,
                 right_goal=epoch[0],rail_confirmed=bool(pair),t=stamp,seq=seq)
        self.track = g
        self.reason = 'short right paired curb and outlet' if pair else 'short right first vote'
        return g


def tangent(finder, capture, ns, goal_id):
    """Short V2L or V2R start: measure a lane axis, never a stop decision."""
    if not capture or not goal_id or not ns or not all(map(math.isfinite,capture)):
        return None
    bar = stripe(finder)
    if not bar or not .174 <= bar[0] <= .365:
        return None
    rows = _rows(finder,bar)
    if not rows:
        return None
    bx, by, _ = bar
    h, x0, y0, _, _ = rows
    c, s = math.cos(h), math.sin(h)
    px, py, a = capture
    heading = _wrap(a+h)
    x = bx+c*x0-s*y0
    y = by+s*x0+c*y0
    line = [float(px+math.cos(a)*x-math.sin(a)*y),
            float(py+math.sin(a)*x+math.cos(a)*y), heading]
    return dict(id=goal_id, ns=ns, line=line)


class Approach:
    """Use a pair of current independent observations only if LK5 lacks a path."""
    def __init__(self, token, start):
        self.token, self.start = token, start
        self.stamp, self.line, self.count = -math.inf, None, 0
        self.noted = False

    def apply(self, s, packet, driver):
        from dataclasses import replace
        from amode_drive.geometry import apply_all, compose, inverse
        j = driver.junction
        if (j.passed or j.path is not None or driver.held
                or getattr(driver,'fm_retry',None) is not None):
            return s, None
        item = packet.get('z20_tangent')
        if not item or item.get('id') != self.token:
            return s, None
        stamp = item['ns']*1e-9
        if stamp < self.start or not 0 <= s.t-stamp <= .30 or stamp < self.stamp:
            return s, None
        if stamp > self.stamp:
            line = tuple(item['line'])
            if len(line)!=3 or not all(map(math.isfinite,line)):
                return s, None
            pair = False
            if self.line is not None and .022 <= stamp-self.stamp <= .38:
                a,b,h = compose(inverse(self.line),line)
                pair = abs(a) <= .025 and abs(b) <= .021 and abs(h) <= .09
            self.count = self.count+1 if pair else 1
            self.line, self.stamp = line, stamp
        if self.count < 2:
            return s, None
        x, y, angle = compose(inverse(self.line),s.odom)
        if not -.365 <= x <= -.12 or abs(y) > .05 or abs(angle) > .24:
            return s, None
        if any(p is not None and len(p)>=3 and 0 <= s.t-t <= driver.choice.age_s
               for p,t in ((s.lane,s.lane_t),(s.edge,s.edge_t))):
            return s, None
        # This short tangent ends precisely at the observed entry station.
        path = apply_all(self.line, [(x*(1-i/14.),0.) for i in range(1,15)])
        return replace(s,edge=path,edge_t=self.stamp), self.line
