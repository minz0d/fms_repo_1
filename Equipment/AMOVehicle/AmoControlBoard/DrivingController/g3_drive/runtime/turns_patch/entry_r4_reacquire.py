"""One bounded V2L stop-and-look attempt. No blind forward motion or preset turn.

The camera supplies an optical proposal computed from the last actual pair.
The caller must supply fresh scan, guard and odometry checks, and must latch
the crossing if this class fails. It must validate recovered paint as a new
steering route before releasing control. A camera prediction never releases it.
"""
from math import atan2, ceil, cos, degrees, dist, hypot, inf, isfinite, pi, radians, sin

def _wrap(a):
    return atan2(sin(a),cos(a))

# Bounds enclosing the Pinky parking body's rear (-.076), front (+.042),
# half width (.055), and the motion guard's front (+.073), half width (.070).
_BODY_X=.080
_BODY_Y=.070
_BODY_MARGIN=.005
MAX_YAW=radians(8.)

def swept_clear(pose,route,yaw_change,half_width):
    """Enclose an entire rectangle over an in-place turn in the finite lane strip.

    In the current heading frame, cover the swept box with a rectangle. Over
    its entire x span the measured centre must be a contiguous, forward-facing
    polyline with enough lateral clearance. No infinite end-tangent extension.
    """
    if not (len(pose)==3 and all(map(isfinite,pose)) and 0<=yaw_change<=MAX_YAW+.001
            and isfinite(half_width) and _BODY_Y+_BODY_MARGIN<half_width<=.105 and route
            and 2<=len(route)<=300):
        return False
    # Include angular braking tolerance within the hard motion envelope.
    envelope=min(MAX_YAW,yaw_change+radians(.8))
    xx=_BODY_X+_BODY_Y*sin(envelope)+_BODY_MARGIN
    yy=_BODY_Y+_BODY_X*sin(envelope)+_BODY_MARGIN
    c,s=cos(pose[2]),sin(pose[2]);path=[]
    for p in route:
        if len(p)<2 or not all(map(isfinite,p[:2])):return False
        x,y=p[0]-pose[0],p[1]-pose[1]
        path.append((c*x+s*y,-s*x+c*y))
    for start,(a,b) in enumerate(zip(path,path[1:])):
        if not a[0]<=-xx<b[0]:continue
        for k in range(start,len(path)-1):
            a,b=path[k:k+2]; dx=b[0]-a[0]
            if dx<=.000005 or abs(b[1]-a[1])>dx:break
            a0=max(a[0],-xx); a1=min(b[0],xx)
            if a1>=a0:
                for x in (a0,a1):
                    y=a[1]+(x-a[0])*(b[1]-a[1])/dx
                    if abs(y)+yy>half_width: return False
            if b[0]>=xx:return True
    return False


def pivot_scan_clear(ranges,angle_min,angle_increment,range_min,range_max,
                     *,mount_x=0.,mount_y=0.,mount_yaw=0.):
    """Freshness is checked by caller. Missing angular coverage cannot prove clearance."""
    if (not all(isfinite(x) for x in (angle_min,angle_increment,range_min,range_max,
                                        mount_x,mount_y,mount_yaw))
            or not (0<abs(angle_increment)<radians(6.) and 0<=range_min<.115<range_max)
            or not (len(ranges)-1)*abs(angle_increment)>=2*pi-radians(9.)):
        return False
    sectors=set()
    # Reject large unknown arcs, including a gap straddling the scan seam.
    first=last=None; largest=0.
    for i,r in enumerate(ranges):
        a=angle_min+i*angle_increment+mount_yaw
        # Positive infinity is a ray beyond measurable range, where reported.
        if r==inf or (isfinite(r) and range_min<=r<=range_max):
            sectors.add(int(((a+pi)%(2*pi))/(2*pi/12)))
            if first is None:first=i
            if last is not None:largest=max(largest,(i-last)*abs(angle_increment))
            last=i
            if r!=inf and hypot(mount_x+r*cos(a),mount_y+r*sin(a)) <= hypot(_BODY_X,_BODY_Y)+.017:
                return False
    if first is None:return False
    seam=max(0.,2*pi-(last-first)*abs(angle_increment))
    return len(sectors)==12 and max(largest,seam)<=radians(12.)


class Reacquire:
    def __init__(self):
        self.active=False; self.used=False; self.failed=False
        self.why='not attempted';self.phase='idle';self.seen=0
        self.seen_seq=None;self.seen_stamp=None;self.last_packet_ns=None;self.last_seq=None
        self.goal=self.demand=self.yaw_delta=0.
        self.t0=None;self.turning=False

    def info(self):
        return dict(reframe_state=self.phase,reframe_reason=self.why,reframe_frames=self.seen,
                    reframe_target_deg=round(degrees(self.demand),2),
                    reframe_yaw_deg=round(degrees(self.yaw_delta),2),reframe_used=self.used)

    def abort(self,why):
        self.active=False; self.failed=True; self.used=True
        self.phase='failed';self.why=why
        return 'failed',0.,why

    def _turn(self,w,why):
        self.why=why
        return 'turn',w,why

    def _fresh_pair(self,m):
        view=m.get('dash_view') or {}; ob=m.get('left_inner') or {}
        if (view.get('state')!='confirmed' or int(ob.get('n_inner',0))<2 or
            ob.get('frame_time_ns')!=m.get('frame_time_ns') or ob.get('seq')!=m.get('seq')):
            return False
        # Match two current measured marks to the same ordered identities.
        # Centre-ROI/footprint checks come from this exact current image.
        live=[z for z in view.get('marks',()) if z.get('current') and z.get('full_detector_footprint')
              and z.get('region')=='inside' and z.get('edge_margin_px',-1)>=8]
        prev=-1
        for xy,tan in zip(self.pair,self.tangents):
            hits=[i for i,q in enumerate(live) if i>prev and dist(xy,q['xy_odom'])<=.035
                  and tan[0]*q['tangent_odom'][0]+tan[1]*q['tangent_odom'][1]>=cos(radians(25))]
            if not hits:return False
            prev=hits[0]
        return True

    def step(self,now,pose,entry_yaw,path,half_width,m,*,last_seq,eligible,safe=False,
             actual_speed=None):
        """('inactive'|'turn'|'failed'|'recovered', yaw_rate, diagnostic).
        Only 'turn' may supply positive yaw; forward v is zero in that mode.
        An unfeasible new attempt leaves standard measured guidance unchanged.
        """
        try:
            return self._step(now,pose,entry_yaw,path,half_width,m,last_seq,eligible,safe,actual_speed)
        except (ValueError,TypeError,KeyError,IndexError,OverflowError,ArithmeticError):
            if self.active:return self.abort('invalid measurement during stationary view')
            return 'inactive',0.,'invalid stationary view measurement'

    def _step(self,now,pose,entry_yaw,path,half_width,m,last_seq,eligible,safe,actual_speed):
        if self.failed:return 'failed',0.,self.why
        if not self.active and self.used:return 'inactive',0.,'attempt spent'
        m=m or {};seq=m.get('seq');stamp=m.get('frame_time_ns');view=m.get('dash_view') or {}
        v_ok=actual_speed is not None and isfinite(actual_speed)
        geometry_ok=len(pose)==3 and all(map(isfinite,pose)) and isfinite(entry_yaw)
        sensor_ok=(safe and v_ok and geometry_ok and isfinite(now) and isinstance(seq,int)
                   and isinstance(stamp,int) and view.get('state') in ('confirmed','edge_of_view',
                        'in_view_unconfirmed','outside_detector_roi','outside_camera_view'))
        if not self.active:
            if not (eligible and sensor_ok and not m.get('left_inner') and abs(actual_speed)<=.08):
                return 'inactive',0.,'not a new eligible loss'
            prop=view.get('reframe')
            if not prop or prop.get('source_seq')!=last_seq:
                return 'inactive',0.,'no matched current optical proposal'
            cp=m.get('pose_odom',())
            if len(cp)!=3 or not all(map(isfinite,cp)) or dist(cp[:2],pose[:2])>.012 or abs(_wrap(cp[2]-pose[2]))>radians(1.8):
                return 'inactive',0.,'camera pose differs from control pose'
            if not (0<seq-last_seq<=3 and 0<stamp-prop['source_ns']<=450_000_000):
                return 'inactive',0.,'old or unrelated pair'
            desired=_wrap(cp[2]+prop['yaw_rad']-pose[2])
            if not radians(.8)<=desired<=MAX_YAW or not swept_clear(pose,path,desired,half_width):
                return 'inactive',0.,'turn-in-place footprint outside measured lane or yaw budget'
            pair,tan=prop['xy'],prop['tangents']
            if len(pair)!=2 or len(tan)!=2 or not .035<=dist(*pair)<=.18:
                return 'inactive',0.,'invalid pair'
            for p,t in zip(pair,tan):
                if not all(map(isfinite,(*p,*t))):return 'inactive',0.,'nonfinite pair'
                yaw=atan2(t[1],t[0])
                along=(p[0]-pose[0])*cos(pose[2])+(p[1]-pose[1])*sin(pose[2])
                if (not .14<=along<=.85 or not radians(3.)<=_wrap(yaw-entry_yaw)<=radians(100.)
                        or not desired+radians(.5)<=_wrap(yaw-pose[2])<=radians(86.)):
                    return 'inactive',0.,'outside measured forward left tangent envelope'
            self.active=self.used=True;self.seen=0;self.origin=tuple(pose)
            self.pair,self.tangents=pair,tan;self.goal=pose[2]+desired;self.demand=desired
            self.t0=now;self.phase='braking';self.start_stamp=stamp
            self.last_packet_ns=stamp;self.last_seq=seq;self.yaw_delta=0.
            return self._turn(0.,'braking before stationary view change')

        if not sensor_ok:return self.abort('camera, guard, lidar or odometry unavailable')
        if stamp<self.last_packet_ns or seq<self.last_seq:return self.abort('camera ordering changed')
        self.last_packet_ns=stamp;self.last_seq=seq
        if not 0<=now-self.t0<=2.6:return self.abort('stationary view timed out')
        self.yaw_delta=_wrap(pose[2]-self.origin[2]);remaining=_wrap(self.goal-pose[2])
        if dist(pose[:2],self.origin[:2])>.014:return self.abort('position moved during stationary view')
        if self.yaw_delta < -radians(1.4) or self.yaw_delta>MAX_YAW or remaining < -radians(1.2):
            return self.abort('outside one-way optical yaw envelope')
        if not swept_clear(pose,path,max(0.,remaining),half_width):
            return self.abort('stationary footprint clearance lost')

        if not self.turning:
            if now-self.t0<.10 or abs(actual_speed)>.008:
                if now-self.t0>.65:return self.abort('translation did not settle')
                return self._turn(0.,'waiting for measured standstill')
            self.turning=True
        if abs(actual_speed)>.016:return self.abort('unexpected translation during stationary view')
        fresh=self._fresh_pair(m)
        if stamp>self.start_stamp and (self.seen_seq!=seq or self.seen_stamp!=stamp):
            if fresh:
                consecutive=self.seen_seq is not None and seq==self.seen_seq+1 and self.seen_stamp<stamp<=self.seen_stamp+450_000_000
                self.seen=self.seen+1 if consecutive else 1
            else:self.seen=0
            self.seen_seq=seq;self.seen_stamp=stamp
        if self.seen>=2:
            self.active=False;self.phase='recovered';self.why='two newly confirmed images of same pair'
            return 'recovered',0.,self.why
        if fresh or remaining<=radians(.45):
            self.phase='confirming'
            return self._turn(0.,'holding for two new measurements')
        self.phase='turning'
        return self._turn(min(.18,max(.065,2.4*remaining)),'left stationary change toward measured pair')
