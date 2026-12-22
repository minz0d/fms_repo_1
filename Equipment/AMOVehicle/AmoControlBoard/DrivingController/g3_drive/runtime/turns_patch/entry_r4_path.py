"""Forward-geometry checks for the left-turn camera path (metres in odom).

Keep the existing entry, distance, continuity and exit-observation checks. Also
inspect the shape *between* observations before allowing the controller to use
a proposed curve. No change to the unobserved travel limit, radius, or map.
"""
from math import ceil, degrees, dist, isfinite, radians
from entry_r2_path import (
    _Line, _angle, _midheading, _stitch, _values, _wrap, aligned_exit, same_exit,
    exit_proposal as _measured_exit, guide_route as _measured_guide,
)

# These limits apply to a proposed shape, before it is driven. Small heading
# corrections remain possible. The existing feedback guard is a separate layer.
_MAX_GUIDE_RETREAT = radians(12.)
_MAX_EXIT_RETREAT = radians(12.)


def reverse_bend(pose, points):
    """Largest sustained rightward change of tangent on the route ahead, radians.

    Use short metric secants rather than individual pixel/vertex directions.
    Heading is unwrapped incrementally; comparisons across the -pi/pi boundary
    and rotated/translated tracks give the same answer. Ignore travelled route.
    """
    line = _Line(points)
    start, _ = line.project(pose)
    length = line.length-start
    if length < .025:
        raise ValueError('insufficient route ahead for bend check')
    # At the two endpoints use a strictly forward/backward chord respectively.
    # No tangent sample extends outside the actual bounded polyline.
    steps = max(2, ceil(length/.010))
    prev = None
    total = peak = retreat = 0.
    for i in range(steps+1):
        s=start+length*i/steps
        a,b=line.at(max(start,s-.013)),line.at(min(line.length,s+.013))
        if dist(a[:2],b[:2]) < .002:
            raise ValueError('route folds at a point')
        h=_angle(a,b)
        if prev is not None:
            total+=_wrap(h-prev)
            peak=max(peak,total)
            retreat=max(retreat,peak-total)
        prev=h
    return retreat


def _measured_chord_knots(samples):
    """Estimate tangents from successive measured centres, keeping all centres."""
    if not samples or not 2<=len(samples)<=240 or any(not _values(p,3) for p in samples):
        raise ValueError('insufficient measured centres')
    q=[samples[0]]
    for m in samples[1:]:
        gap=dist(q[-1][:2],m[:2])
        if gap<.014:continue
        # Keep the original angular/distance checks even for noisy paint tangents.
        chord=_angle(q[-1],m)
        if gap>.35 or max(abs(_wrap(chord-h)) for h in (q[-1][2],m[2]))>radians(58):
            raise ValueError('inconsistent dash order or tangent')
        q.append(m)
    if len(q)<3:
        raise ValueError('insufficient adjacent chords')
    heads=[_angle(a,b) for a,b in zip(q,q[1:])]
    # If the measured *positions* form a large counter-turn, changing tangents
    # would hide that disagreement. A later observation must resolve it.
    total=peak=0.
    for a,b in zip(heads,heads[1:]):
        total += _wrap(b-a)
        peak=max(peak,total)
        if peak-total>_MAX_GUIDE_RETREAT:
            raise ValueError('measured centres reverse against left turn')
    out=[]
    for i,p in enumerate(q):
        if i==0: h=heads[0]
        elif i==len(q)-1: h=heads[-1]
        else:
            l0,l1=dist(q[i-1][:2],p[:2]),dist(p[:2],q[i+1][:2])
            h=_midheading(heads[i-1],heads[i],l0/(l0+l1))
        out.append((p[0],p[1],h))
    return out


def guide_route(pose, samples, prior=None, half_width=.0875):
    """Use the measured guide. Correct only unsupported bends between its knots."""
    route, why=_measured_guide(pose,samples,prior,half_width)
    if route is None:
        return None,why
    try:
        retreat=reverse_bend(pose,route)
        if retreat<=_MAX_GUIDE_RETREAT:
            return route,why
        # An individual far mark can be foreshortened or truncated. If its
        # fitted tangent bends the connector back, try the observed centre
        # chords. No points are moved, appended, or inferred beyond the last.
        knots=_measured_chord_knots(samples)
        retry=_stitch(pose,knots,prior,half_width)
        if reverse_bend(pose,retry)<=_MAX_GUIDE_RETREAT:
            return retry,'accepted measured centre chords'
        return None,'guide reverses against left turn'
    except (ValueError,IndexError,TypeError,OverflowError) as e:
        return None,str(e)


def exit_proposal(pose, entry_yaw, progress_rad, lane, prior, half_width=.0875):
    """Approve a visible exit only if its complete proposed join also turns safely."""
    proposal,why=_measured_exit(pose,entry_yaw,progress_rad,lane,prior,half_width)
    if proposal is None:
        return None,why
    try:
        retreat=reverse_bend(pose,proposal['route'])
        if not isfinite(retreat) or retreat>_MAX_EXIT_RETREAT:
            return None,'exit connector reverses against left turn'
        proposal['reverse_bend_deg']=round(degrees(retreat),2)
        return proposal,why
    except (ValueError,IndexError,TypeError,OverflowError) as e:
        return None,str(e)
