"""Finite camera-centre paths for Pinky's left crossing. Inputs are metres in odom.

No map, turn radius, elapsed-time trajectory or assumed location of an exit.
Call guide_route / exit_proposal on a *new* camera observation only. The caller
holds an accepted path unchanged between observations and bounds blind travel.
"""
from bisect import bisect_right
from math import atan2, ceil, cos, degrees, dist, hypot, isfinite, pi, radians, sin


def _wrap(x):
    return atan2(sin(x), cos(x))


def _angle(p, q):
    return atan2(q[1]-p[1], q[0]-p[0])


def _axes(p, q, heading):
    dx, dy = q[0]-p[0], q[1]-p[1]
    return dx*cos(heading)+dy*sin(heading), -dx*sin(heading)+dy*cos(heading)


def _values(data, n):
    return len(data) >= n and all(isfinite(v) for v in data[:n])


def _midheading(a, b, weight):
    return a+weight*_wrap(b-a)


class _Line:
    """Finite projection and arc-length sampling; never extend a missing route."""
    def __init__(self, coords):
        self.p, self.c = [], []
        for p in coords:
            if not _values(p, 2):
                raise ValueError('invalid point')
            q = (p[0], p[1])
            step = dist(self.p[-1], q) if self.p else 0.
            if not self.p or step > .0001:
                self.p.append(q)
                self.c.append(self.c[-1]+step if self.c else 0.)
        if len(self.p) < 2:
            raise ValueError('short path')
        self.length = self.c[-1]

    def at(self, s):
        s = min(self.length, max(0., s))
        i = min(len(self.p)-2, max(0, bisect_right(self.c, s)-1))
        a,b = self.p[i:i+2]
        u = (s-self.c[i])/(self.c[i+1]-self.c[i])
        return a[0]+u*(b[0]-a[0]), a[1]+u*(b[1]-a[1]), _angle(a,b)

    def project(self, q, lo=0.):
        best = (float('inf'), self.length)
        for i, (a,b) in enumerate(zip(self.p,self.p[1:])):
            if self.c[i+1] < lo:
                continue
            length = self.c[i+1]-self.c[i]
            dx, dy = b[0]-a[0], b[1]-a[1]
            u = ((q[0]-a[0])*dx+(q[1]-a[1])*dy)/length**2
            u = min(1., max(0., u, (lo-self.c[i])/length))
            x,y = a[0]+u*dx,a[1]+u*dy
            best = min(best, (hypot(q[0]-x,q[1]-y),self.c[i]+u*length))
        return best[1], best[0]

    def sample(self, first, last):
        n=max(1,ceil(max(0.,last-first)/.014))
        return [self.at(first+(last-first)*i/n)[:2] for i in range(n+1)]


def _curve(a,b):
    """Cubic Hermite joining measured tangents without an artificial counter-turn."""
    chord = dist(a[:2], b[:2])
    h = _angle(a,b)
    if chord < .008 or max(abs(_wrap(h-a[2])),abs(_wrap(h-b[2]))) > radians(69):
        raise ValueError('disconnected observation')
    m0 = m1 = chord
    dyaw = _wrap(b[2]-a[2])
    if abs(sin(dyaw)) > .035:
        # The chord can be resolved into lengths along the two end tangents.
        # Keep both Bezier controls on this forward-facing tangent triangle.
        # Otherwise a long straight entry followed by a bend may first swing
        # right purely to meet the later left-facing endpoint tangent.
        c0 = chord*sin(b[2]-h)/sin(dyaw)
        c1 = chord*sin(h-a[2])/sin(dyaw)
        if c0 >= 0. and c1 >= 0.:
            m0, m1 = min(chord,2.85*c0), min(chord,2.85*c1)
    n = max(2,ceil(chord/.014))
    pts = []
    for i in range(1,n+1):
        u=i/n; v=1-u
        w=(1+2*u)*v*v; z=u*u*(3-2*u)
        p=u*v*v*m0; q=-u*u*v*m1
        pts.append((w*a[0]+z*b[0]+p*cos(a[2])+q*cos(b[2]),
                    w*a[1]+z*b[1]+p*sin(a[2])+q*sin(b[2])))
    return pts


def _stitch(pose, samples, prior, half_width, exit_mode=False, start_s=None):
    prior_line = _Line(prior) if prior else None
    if prior_line:
        sr, err = prior_line.project(pose)
        at = prior_line.at(sr)
        if err > half_width or abs(_wrap(at[2]-pose[2])) > radians(48):
            raise ValueError('robot outside approved path')
        anchor_s=min(prior_line.length,max(sr, start_s if start_s is not None else sr+.025))
        anchor=prior_line.at(anchor_s)
        path=prior_line.sample(max(0.,sr-.11),anchor_s)
        if len(path)==2 and dist(*path)<.0001:
            path=path[:1]
    else:
        if exit_mode:
            raise ValueError('no incoming measured path')
        anchor=pose
        path=[(pose[0]-.10*cos(pose[2]),pose[1]-.10*sin(pose[2])),tuple(pose[:2])]
    # Discard only the initial portion already at or behind the join. Preserve
    # the tail, including measurements that face across the current heading.
    j=next((i for i,q in enumerate(samples)
            if _axes(anchor,q,anchor[2])[0] > .045 and dist(anchor[:2],q[:2]) > .065),None)
    if j is None:
        raise ValueError('no centre ahead')
    samples=samples[j:]
    if (not exit_mode and dist(anchor[:2],samples[0][:2]) > (.52 if prior_line else .48)):
        raise ValueError('unobserved gap to centre')
    if exit_mode and dist(anchor[:2],samples[0][:2]) > .40:
        raise ValueError('unobserved gap to exit')
    if not prior_line:
        f,l = _axes(anchor,samples[0],anchor[2])
        if l < -half_width*.58 or degrees(_wrap(samples[0][2]-anchor[2])) < -20:
            raise ValueError('initial centre points across entry')
    for q in samples:
        if dist(anchor[:2],q[:2]) < .008:
            continue
        path.extend(_curve(anchor,q))
        anchor=q
    # Keep a finite endpoint. No appended generic quarter circle / long exit.
    line=_Line(path)
    s_new, _ = line.project(pose)
    if line.length-s_new < .085:
        raise ValueError('measured centre ends here')
    if prior_line:
        for look in (.07,.14,.22):
            if sr+look > prior_line.length or s_new+look > line.length:
                continue
            a,b=prior_line.at(sr+look),line.at(s_new+look)
            if dist(a[:2],b[:2]) > .68*half_width or abs(_wrap(a[2]-b[2])) > radians(33):
                raise ValueError('centre jumps from approved path')
    return line.p


def guide_route(pose, samples, prior=None, half_width=.0875):
    """Ordered independent centre samples (x,y,tangent yaw) → odom route or None."""
    try:
        if not _values(pose,3) or not isfinite(half_width) or half_width<=0:
            raise ValueError('invalid geometry')
        if not samples or len(samples)<2 or len(samples)>240 or any(not _values(q,3) for q in samples):
            raise ValueError('insufficient measured centres')
        q=[samples[0]]
        for b in samples[1:]:
            a=q[-1]; ds=dist(a[:2],b[:2])
            if ds < .014:
                continue
            if ds > .35 or max(abs(_wrap(_angle(a,b)-ang)) for ang in (a[2],b[2])) > radians(58):
                raise ValueError('inconsistent dash order or tangent')
            q.append(b)
        if len(q)<2:
            raise ValueError('short dash chain')
        knots=[]
        for i,a in enumerate(q):
            h=_angle(q[max(0,i-1)],q[min(len(q)-1,i+1)])
            # Neighbours reduce tangent jitter. End tangents retain local paint direction.
            knots.append((a[0],a[1],_midheading(a[2],h,.25 if i in (0,len(q)-1) else .55)))
        return _stitch(pose,knots,prior,half_width), 'accepted'
    except (ValueError, IndexError, TypeError, OverflowError) as e:
        return None, str(e)


def exit_proposal(pose, entry_yaw, progress_rad, lane, prior, half_width=.0875):
    """Qualify a fresh observed V6 lane as the left outlet; do not call on edge alone."""
    try:
        if not _values(pose,3) or not all(isfinite(v) for v in (entry_yaw,progress_rad,half_width)) or half_width<=0:
            raise ValueError('invalid exit pose')
        if not radians(25)<=progress_rad<=radians(130):
            raise ValueError('insufficient or excessive left progress')
        if not lane or len(lane)<4 or len(lane)>1500 or not prior:
            raise ValueError('no observed outlet/incoming route')
        obs=_Line(lane); base=_Line(prior)
        # Real observed lane extent and direction. Take the part nearest to / in
        # front of the robot, avoiding extrapolation from an unobserved straight.
        start,_=obs.project(pose)
        stop=min(obs.length, start+.38)
        if stop-start < .13:
            raise ValueError('outlet sighting too short')
        length=min(.20,stop-start)
        a,m,b=[obs.at(start+t*length) for t in (0.,.5,1.)]
        h=_angle(a,b); h0,h1=_angle(a,m),_angle(m,b)
        if dist(a[:2],b[:2])<.90*length or max(abs(_wrap(v-h)) for v in (h0,h1))>radians(13):
            raise ValueError('unstable outlet direction')
        if abs(_wrap(h-entry_yaw-pi/2))>radians(29) or abs(_wrap(h-pose[2]))>radians(65):
            raise ValueError('lane does not lead to left outlet')
        # Look for actual spatial and directional agreement with a future part
        # of the incoming track. A close transverse intersection is insufficient.
        sr,_=base.project(pose); candidates=[]
        for s in (start,start+length*.45,start+length*.9):
            z=obs.at(s); sp,err=base.project(z, sr); ref=base.at(sp)
            along,lat=_axes(ref,z,ref[2]); dh=abs(_wrap(h-ref[2]))
            overlap=err<=.85*half_width and dh<=radians(40)
            # If measured dashes ended just before the new lane, permit a short
            # forward bridge only along their last tangent, with bounded lateral gap.
            bridge=(base.length-sp<.025 and .0<=along<=.19
                    and abs(lat)<=.78*half_width and dh<=radians(47))
            if overlap or bridge:
                candidates.append((err,sp))
        if not candidates:
            raise ValueError('outlet disconnected from measured guide')
        sp=min(candidates)[1]
        knots=[]
        # Use interpolated *observed* points and a smoothed local tangent.
        n=max(4,ceil((stop-start)/.04))
        for i in range(n+1):
            s=start+(stop-start)*i/n; z=obs.at(s)
            tangent=_angle(obs.at(max(start,s-.04)),obs.at(min(stop,s+.04)))
            if abs(_wrap(tangent-h))>radians(28):
                raise ValueError('outlet turns across measured strip')
            knots.append((z[0],z[1],tangent))
        route=_stitch(pose,knots,prior,half_width,True,min(sr+.16,max(sr,sp-.09)))
        return {'route':route,'heading':h,'point':a[:2],'end':obs.at(stop)[:2],
                'strip':[q[:2] for q in knots]}, 'observed outlet'
    except (ValueError, IndexError, TypeError, OverflowError) as e:
        return None,str(e)


def same_exit(a,b,half_width=.0875):
    """Compare finite strips across time; movement along the same lane is expected."""
    if not a or not b or abs(_wrap(a['heading']-b['heading']))>radians(12):
        return False
    h=_midheading(a['heading'],b['heading'],.5)
    # Put both strips on a common longitudinal axis; compare at their overlapping
    # stations, not at different origins of a moving camera.
    def interval(p):
        x0,y0=_axes(a['point'],p['point'],h); x1,y1=_axes(a['point'],p['end'],h)
        return x0,y0,x1,y1
    x,y,u,v=interval(a); X,Y,U,V=interval(b)
    if u-x<.07 or U-X<.07:
        return False
    lo,hi=max(x,X),min(u,U)
    if lo-hi > .045:
        return False
    return max(abs(y+(s-x)*(v-y)/(u-x)-Y-(s-X)*(V-Y)/(U-X)) for s in (lo,hi)) <= .62*half_width


def aligned_exit(pose, proposal,half_width=.0875):
    """Arrive on the originally confirmed, finite observed lane, facing forward."""
    if not proposal or not _values(pose,3):
        return False
    line = _Line(proposal['strip'])
    s,error=line.project(pose)
    _,_,tangent=line.at(s)
    # Endpoint projection alone cannot distinguish a pose before/after the
    # visible strip. Permit only a small measurement tolerance at the near end.
    along,_=_axes(proposal['point'],pose,proposal['heading'])
    return along >= -.028 and error <= .62*half_width and abs(_wrap(tangent-pose[2]))<=radians(18)
