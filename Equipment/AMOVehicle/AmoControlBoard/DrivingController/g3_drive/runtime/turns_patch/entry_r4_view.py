"""Read-only visibility of measured inner dashes in the current camera view.

This module records actual camera mark coordinates, projects them via calibrated
ground geometry and labels their expected image positions. A projection or a
clipped white feature is never a new observation. There is no steering, departure
permission, cargo, map or previous run input.
"""
from collections import Counter, deque
from math import cos, dist, hypot, isfinite, radians, sin

# GuideFinder.dash_points uses this rectangular ground ROI and horizon + 10.
DEFAULT_ROI = (.15, .85, -.65, .65)
# Nominal 45 x 15 mm painted dash for explaining edge truncation in the image.
# Only the projected centre is measured; footprint clipping is approximate.
NOMINAL_HALF_LENGTH = .0225
NOMINAL_HALF_WIDTH = .0075


def project_mark(xy_odom, tangent_odom, pose, ground, image_shape, roi=DEFAULT_ROI):
    """Project one measured mark (and nominal footprint) for this robot pose.

    Uses the active ROS calibration object. 'inside_image' tests the physical
    mark centre. 'in_detector_roi' additionally tests the floor mask centre.
    'clipped_*' means its nominal footprint crosses the image boundary and is
    distinct from 'outside_*' (the entire nominal dash lies beyond that edge).
    """
    h, w = int(image_shape[0]), int(image_shape[1])
    if h <= 0 or w <= 0 or not all(isfinite(v) for v in (*xy_odom, *tangent_odom, *pose)):
        raise ValueError("invalid mark, pose or image shape")
    x, y = xy_odom[0] - pose[0], xy_odom[1] - pose[1]
    c, s = cos(pose[2]), sin(pose[2])
    fx, fy = c*x + s*y, -s*x + c*y
    tx, ty = tangent_odom
    mag = hypot(tx, ty)
    if mag < 1.e-6:
        raise ValueError("dash tangent unavailable")
    tx, ty = (c*tx + s*ty)/mag, (-s*tx + c*ty)/mag
    p = ground.pixel(fx, fy)
    base = [round(fx, 4), round(fy, 4)]
    if p is None:
        return dict(region='behind_camera', pixel=None, base=base,
                    inside_image=False, in_detector_roi=False, full_detector_footprint=False)
    u, v = map(int, p)
    in_view = 0 <= u < w and 0 <= v < h
    x0, x1, y0, y1 = roi
    inside_roi = in_view and x0 <= fx <= x1 and y0 <= fy <= y1 and v >= ground.horizon + 10
    # At very shallow depth some corners can lie behind the lens. Such a
    # footprint cannot establish visibility; keep the centre projection only.
    corners = [(fx + a*tx - b*ty, fy + a*ty + b*tx)
               for a in (-NOMINAL_HALF_LENGTH, NOMINAL_HALF_LENGTH)
               for b in (-NOMINAL_HALF_WIDTH, NOMINAL_HALF_WIDTH)]
    footprint = [ground.pixel(x,y) for x,y in corners]
    full_roi = inside_roi and all(x0<=x<=x1 and y0<=y<=y1 and q is not None
                                  and 0<=q[0]<w and ground.horizon+10<=q[1]<h
                                  for (x,y),q in zip(corners,footprint))
    region = 'inside' if inside_roi else 'outside_detector_roi'
    edge_margin = None
    if any(q is None for q in footprint):
        region = 'projection_ambiguous'
    else:
        xx = [p[0] for p in footprint] + [u]
        yy = [p[1] for p in footprint] + [v]
        edge_margin = int(min(min(xx),w-1-max(xx),min(yy),h-1-max(yy)))
        for ax, edge, side in ((xx, 0, 'left'), (xx, w-1, 'right'),
                               (yy, 0, 'top'), (yy, h-1, 'bottom')):
            beyond = [a < edge if side in ('left','top') else a > edge for a in ax]
            if all(beyond):
                region = 'outside_' + side
                break
        else:
            sides = (('left', min(xx)<0), ('right', max(xx)>=w),
                     ('top', min(yy)<0), ('bottom', max(yy)>=h))
            edges = [name for name,test in sides if test]
            if edges:
                region = 'clipped_' + '_'.join(edges)
    return dict(region=region, pixel=[u,v], base=base,
                inside_image=in_view, in_detector_roi=bool(inside_roi),
                full_detector_footprint=bool(full_roi),edge_margin_px=edge_margin)


def _rows(inner):
    ii, cc, tt = [inner.get(k, ()) for k in ('inner_odom','points_odom','tangents_odom')]
    if not 2 <= len(ii) == len(cc) == len(tt) <= 12:
        return ()
    result = []
    for i,c,t in zip(ii,cc,tt):
        if len(i) != 2 or len(c) != 2 or len(t) != 2 or not all(map(isfinite, (*i,*c,*t))):
            return ()
        result.append((tuple(i),tuple(c),tuple(t)))
    return tuple(result)


class DashView:
    """Temporary own-run measured inner paint for overlays and post-run diagnostics."""
    def __init__(self):
        self.reset()

    def reset(self):
        self.cache = deque(maxlen=90)
        self.marks = ()
        self.last_pair_stable=False
        self.source_seq=None
        self.source_pose=None
        self.last_observed = None
        self.last_stamp = None
        self.last_pose = None

    def inspect(self, inner, pose, stamp_ns, ground, image_shape, pose_fresh=True):
        # No changing pose from a carried robot can be resolved with wheel odom.
        # Never interpret an on-screen prediction as proof that paint is visible.
        empty = dict(state='no_reference', marks=[], live=0, age_s=None, counts={})
        if (not pose_fresh or pose is None or ground is None or
            len(pose)!=3 or not all(map(isfinite,pose))):
            empty['state']='no_current_pose'
            return empty
        if tuple(getattr(ground, 'size', (image_shape[1], image_shape[0]))) != (image_shape[1], image_shape[0]):
            empty['state']='image_calibration_size_mismatch'
            return empty
        if self.last_stamp is not None:
            if stamp_ns <= self.last_stamp:
                empty['state']='old_frame'
                return empty
            if (abs(stamp_ns-self.last_stamp) > 2_000_000_000 or
                    dist(pose[:2],self.last_pose[:2]) > .20 or
                    cos(pose[2]-self.last_pose[2]) < .76):
                self.reset()
        self.last_stamp = stamp_ns
        self.last_pose = tuple(pose)
        while self.cache and stamp_ns-self.cache[0][0] > 10_000_000_000:
            self.cache.popleft()

        live = _rows(inner) if inner and inner.get('frame_time_ns') == stamp_ns else ()
        if live:
            previous = self.cache[-1] if self.cache else None
            seq=inner.get('seq')
            # A look proposal can refer only to the same final two measured
            # dashes seen in two independent, consecutive source images.
            self.last_pair_stable=bool(len(live)==2 and isinstance(seq,int) and
                self.source_seq is not None and seq==self.source_seq+1 and previous and
                0<stamp_ns-previous[0]<=450_000_000 and len(previous[1])==2 and all(
                    dist(a[0],b[0])<=.035 and a[2][0]*b[2][0]+a[2][1]*b[2][1]>=cos(radians(25))
                    for a,b in zip(live,previous[1])))
            self.source_seq=seq
            self.source_pose=tuple(pose)
            self.cache.append((stamp_ns,live))
            current = [(('live', i, stamp_ns) + (row[0],row[2])) for i,row in enumerate(live)]
            previous = []
            # The support knots are lane *centres*. Find the actual original
            # mark that generated each old centre; do not fabricate a mark from
            # half-width or a route. If the recorded source timed out, omit it.
            sup = inner.get('measured_support') or {}
            stamp = sup.get('source_frame_ns')
            old = next((row for ns,row in reversed(self.cache) if ns==stamp), ())
            knots = sup.get('knots') or ()
            before, after = sup.get('before',0), sup.get('after',0)
            if old and before+len(live)+after==len(knots):
                for j,pt in enumerate(knots):
                    if before <= j < before+len(live):
                        continue
                    matching = [r for r in old if dist(pt[:2],r[1]) <= .002]
                    if len(matching)==1:
                        m = matching[0]
                        previous.append((('near_history' if j<before else 'far_history'),
                                         j,stamp,m[0],m[2]))
            self.marks = tuple(current + previous)
            self.last_observed=stamp_ns
        if self.last_observed is None:
            return empty
        age=(stamp_ns-self.last_observed)*1.e-9
        if age > 20.:
            self.marks=()
            empty.update(state='reference_expired',age_s=round(age,2))
            return empty
        marks=[]
        count=Counter()
        for origin,j,ns,xy,tan in self.marks:
            z=project_mark(xy,tan,pose,ground,image_shape)
            confirmed=origin=='live' and bool(live)
            z.update(origin=('last_live' if origin=='live' and not live else origin),
                     index=j, current=confirmed, age_s=round((stamp_ns-ns)*1.e-9,3),
                     xy_odom=xy,tangent_odom=tan)
            count[z['region']]+=1
            marks.append(z)
        if live:
            state='confirmed'
        elif any(m['region']=='inside' and m['in_detector_roi'] for m in marks):
            state='in_view_unconfirmed'
        elif any(m['region'].startswith('clipped') for m in marks):
            state='edge_of_view'
        elif any(m['inside_image'] for m in marks):
            state='outside_detector_roi'
        else:
            state='outside_camera_view'
        report=dict(state=state,live=len(live),marks=marks,age_s=round(age,3),counts=dict(count))
        if (not live and self.last_pair_stable and 0<age<=.45 and self.source_pose
                and dist(self.source_pose[:2],pose[:2])<=.035 and cos(self.source_pose[2]-pose[2])>=cos(radians(4.))):
            pair=[z for z in marks if z['origin']=='last_live']
            if (len(pair)==2 and all(z['region'] in ('clipped_left','outside_left')
                    and z['base'][0]>.14 and z['base'][1]>0. and z['pixel'] is not None
                    and -.09*image_shape[1]<=z['pixel'][0]<=.07*image_shape[1] for z in pair)):
                for degrees in range(1,9):
                    delta=radians(degrees)
                    new_pose=(pose[0],pose[1],pose[2]+delta)
                    projected=[project_mark(z['xy_odom'],z['tangent_odom'],new_pose,ground,image_shape) for z in pair]
                    if all(z['region']=='inside' and z['full_detector_footprint']
                           and z['edge_margin_px']>=12 for z in projected):
                        report['reframe']=dict(yaw_rad=delta,source_ns=self.last_observed,source_seq=self.source_seq,
                            xy=[z['xy_odom'] for z in pair],tangents=[z['tangent_odom'] for z in pair],
                            predicted_pixels=[z['pixel'] for z in projected])
                        break
        return report


def draw_view(img, report):
    """Draw rings at predicted positions; return one line for the debug legend."""
    if not report:
        return "FOV: no data"
    import cv2
    n_left = n_right = ni = edge = 0
    h,w=img.shape[:2]
    for m in report.get('marks', ()):
        reg=m['region']
        if reg.startswith('clipped'): edge+=1
        if reg.startswith('outside_left'): n_left+=1
        if reg.startswith('outside_right'): n_right+=1
        if m['inside_image']:
            ni+=1
        if m['pixel'] is None or m['current']:
            continue
        u,v=m['pixel']
        if 0 <= u < w and 0 <= v < h:
            colour=(255,180,40)
            cv2.circle(img,(u,v),7,colour,1,cv2.LINE_AA)
        elif (reg.startswith(('outside_left','clipped_left','outside_right','clipped_right'))
              and 0 <= v < h):
            left = u < 0
            x = 2 if left else w-3
            d = 7 if left else -7
            cv2.line(img,(x,v),(x+d,min(v+3,h-1)),(255,180,40),1,cv2.LINE_AA)
            cv2.line(img,(x,v),(x+d,max(v-3,0)),(255,180,40),1,cv2.LINE_AA)
    return f"FOV est: {report['state']}  in {ni}  edge {edge}  off L{n_left}/R{n_right}"
