"""Camera-side left-turn tracker for a painted inner dashed boundary.

x is forward, y left; a tangent (u,v) moves in the selected travel direction.
The centre is the observed inner edge plus half a lane along (v,-u). Output
covers the observed interval only. No circle, radius or map path is followed.
All lengths in metres. No ROS API, drive command or replay dependency.
"""
from math import atan2, cos, hypot, isfinite, radians, sin, tan
from statistics import median

def _angle(a,b):
    return atan2(a[0]*b[1]-a[1]*b[0],a[0]*b[0]+a[1]*b[1])

def _unit(x,y):
    n=hypot(x,y)
    return (x/n,y/n) if n>1e-7 else (0.,0.)

def _dist(a,b):
    return hypot(a[0]-b[0],a[1]-b[1])

def _world(m,pose):
    x,y,u,v=m; a,b,t=pose; c,s=cos(t),sin(t)
    return a+c*x-s*y,b+s*x+c*y,c*u-s*v,s*u+c*v

def _offset(m,w):
    x,y,u,v=m
    return x+w*v,y-w*u,u,v

def _same_mark(a,b,dist=.036,angle=radians(25)):
    return _dist(a,b)<=dist and abs(_angle(a[2:],b[2:]))<=angle

class _MeasuredPairs:
    """Identity of adjacent painted marks measured during this approach.

    Each entry is two actual mark centres and their measured tangents in odom.
    A pair becomes a reference only after it occurs in two confirmed frames.
    References can identify a new observation. They cannot form an observation.
    """
    def __init__(self):
        self.pairs=[]

    def purge(self,stamp,pose):
        self.pairs[:]=[e for e in self.pairs if 0<=stamp-e[4]<=25_000_000_000
                       and _dist(pose,e[5])<=.85]

    def register(self,row,seq,stamp,pose):
        for a,b in zip(row,row[1:]):
            if not .034<=_dist(a,b)<=.175:continue
            match=next((e for e in self.pairs if _same_mark(a,e[0],.029) and
                        _same_mark(b,e[1],.029)),None)
            if match:
                if match[3]==seq:continue
                confirmed=(match[2] or (seq==match[3]+1 and 0<stamp-match[4]<=600_000_000))
                # Store a paired observation, not an ever-drifting path. An
                # anchored pair keeps its measured geometry as the view crops.
                match[2:]=[confirmed,seq,stamp,tuple(pose)]
            else:
                self.pairs.append([a,b,False,seq,stamp,tuple(pose)])
        self.pairs.sort(key=lambda e:(bool(e[2]),e[4]),reverse=True)
        del self.pairs[36:]

    def matching_indices(self,row):
        """Saw the same *ordered pair* again. No curve extension or nearest-line guess."""
        hits=set()
        for i,(a,b) in enumerate(zip(row,row[1:])):
            for p,q,confirmed,*_ in self.pairs:
                if (confirmed and _same_mark(a,p) and _same_mark(b,q)
                        and abs(_dist(a,b)-_dist(p,q))<=.034):
                    hits.update((i,i+1))
                    break
        return hits

    def visible_anchors(self,marks):
        refs=[p for a,b,valid,*_ in self.pairs if valid for p in (a,b)]
        return sum(any(_same_mark(z,p,.030,radians(20)) for p in refs) for z in marks)

    def compatible(self,row,hits):
        # A row which overlaps a reference pair and then forks onto another
        # line inside known support is not good evidence. Locally adjudicate
        # using the two directions and chord of an actually measured pair.
        for i,z in enumerate(row):
            if i in hits:continue
            nearby=[_projection(z,(a,b),.0) for a,b,ok,*_ in self.pairs if ok
                    and _dist(z,a)<=.17 and _dist(z,b)<=.17
                    and ((z[0]-a[0])*a[2]+(z[1]-a[1])*a[3])>=0.
                    and ((z[0]-b[0])*b[2]+(z[1]-b[1])*b[3])<=0.]
            if nearby and not any(d<=.042 and h<=radians(28) for d,h in nearby):
                return False
        return True

def _projection(m,path,extension):
    """Distance and tangent difference to actual ordered polyline within its support."""
    x,y,u,v=m; best=(1e6,3.15)
    for j,(a,b) in enumerate(zip(path,path[1:])):
        dx,dy=b[0]-a[0],b[1]-a[1]; length=hypot(dx,dy)
        if length<1e-4: continue
        dx,dy=dx/length,dy/length
        t=(x-a[0])*dx+(y-a[1])*dy
        lo=-extension if j==0 else 0.
        hi=length+(extension if j==len(path)-2 else 0.)
        t=max(lo,min(hi,t))
        if t<0.:
            rx,ry=a[0]+t*a[2],a[1]+t*a[3]; h=a[2:]
        elif t>length:
            rx,ry=b[0]+(t-length)*b[2],b[1]+(t-length)*b[3]; h=b[2:]
        else:
            f=t/length
            rx,ry=a[0]+t*dx,a[1]+t*dy
            h=_unit((1-f)*a[2]+f*b[2],(1-f)*a[3]+f*b[3])
        err=hypot(x-rx,y-ry)
        if err<best[0]:
            best=(err,abs(_angle((u,v),h)))
    return best

def _agrees(path,prior,ext=.087):
    """Require distinct tangential support and reject a fork inside shared coverage."""
    hits=0
    for m in path:
        dist,ang=_projection(m,prior,ext)
        if dist<=.044 and ang<=radians(27):
            hits+=1
        elif dist<=.14:
            # A point beyond either end may be new, genuine continuation.
            begin,end=prior[0],prior[-1]
            ahead=(m[0]-end[0])*end[2]+(m[1]-end[1])*end[3]
            behind=(m[0]-begin[0])*begin[2]+(m[1]-begin[1])*begin[3]
            if ahead<=ext and behind>=-ext:
                return False
    return hits>=2

def _joins_tail(path, tail, w):
    """Actual new marks may start slightly beyond the previous observed tail."""
    x,y,u,v=tail; nx,ny,nu,nv=path[0]
    tx,ty=nx-x,ny-y
    along,lat=tx*u+ty*v,u*ty-v*tx
    if not -.55*w<=along<=min(.155,1.65*w):return False
    if abs(lat)>.27*w+.14*max(0.,along):return False
    dyaw=_angle((u,v),(nu,nv))
    if not -radians(17)<=dyaw<=radians(35):return False
    if along>.045 and abs(_angle(_unit(tx,ty),_unit(u+nu,v+nv)))>radians(20):
        return False
    # Demand genuinely forward continuation. A chain that only crosses the
    # old endpoint sideways must not become a new path.
    last=path[-1]
    return (last[0]-x)*u+(last[1]-y)*v > .03

def _lead(centre):
    # Only for identifying an approach when no stop line is present: a short
    # smooth bend leaving the entry axis has approximately half-angle chord
    # direction. This estimate is never used as a target or to fit a radius.
    estimates=[]
    for x,y,u,v in centre:
        h=atan2(v,u)
        if radians(12)<=h<=radians(68):
            estimates.append(x-y/tan(.5*h))
    if len(estimates)<2: return None
    s=median(estimates)
    if max(abs(z-s) for z in estimates)>.13 or not -.10<=s<=.50:
        return None
    return s

class InnerDashTracker:
    """Returns only fresh, visually supported left-lane-centre samples in odom."""
    def __init__(self,half_width):
        if not isfinite(half_width) or not .015<=half_width<=.35:
            raise ValueError("unusable lane half width")
        self.w=half_width
        self.anchor=None; self.proposal=None; self.last_stamp=0; self.last_seq=None
        self.was_crossing=False; self.last_reason='waiting for camera'
        self.last_pose=None; self.anchor_pose=None
        self.one_prev=None; self.one_hint=None
        self.history=_MeasuredPairs()
        self.diagnostics={}
    def _none(self,why):
        self.last_reason=why; self.proposal=None
        return None
    def _weak_or_none(self,marks,pose,seq,stamp_ns,crossing,why):
        # One mark has a direction but cannot establish a fresh driving curve.
        # Two distinct frames seeing that mark may help associate a subsequent
        # chain. Unrelated markings elsewhere in the image do not count.
        options=[]
        if self.anchor and crossing:
            end=self.anchor[0][-1]
            for m in marks:
                z=_world(_offset(m,self.w),pose)
                d,angle=_projection(z,self.anchor[0],.08)
                if (d<=.030 and angle<=radians(18) and _dist(z,end)<=.13
                        and (z[0]-end[0])*end[2]+(z[1]-end[1])*end[3]>=-.025):
                    options.append(z)
        if len(options)==1:
            z=options[0];prev=self.one_prev
            self.one_prev=z,seq,stamp_ns
            if (prev and seq==prev[1]+1 and 0<stamp_ns-prev[2]<=450_000_000
                    and _dist(prev[0],z)<.030
                    and abs(_angle(prev[0][2:],z[2:]))<radians(18)):
                self.one_hint=z,stamp_ns
            return self._none('one associated mark; waiting for a second distinct mark')
        self.one_prev=None
        return self._none(why)
    def observe(self,shapes,pose,seq,stamp_ns,crossing=False):
        self.diagnostics={'association':'none','oriented':0,'current_matches':0,
                          'confirmed_pairs':0}
        if len(pose)!=3 or not all(isfinite(a) for a in pose):
            return self._none('invalid odometry')
        if seq==self.last_seq or stamp_ns<=self.last_stamp:
            return self._none('duplicate or stale frame')
        if (self.was_crossing and not crossing) or (self.last_pose is not None
                and (_dist(self.last_pose,pose)>.25
                     or abs(_angle((cos(self.last_pose[2]),sin(self.last_pose[2])),
                                   (cos(pose[2]),sin(pose[2]))))>radians(45))):
            self.anchor=None; self.proposal=None
        if self.anchor and not crossing and (stamp_ns-self.anchor[2])*1e-9>1.0:
            self.anchor=None; self.proposal=None
        if self.anchor and self.anchor_pose and _dist(self.anchor_pose,pose)>.60:
            # Turn memory is local. Never use one old intersection to seed another.
            self.anchor=None;self.proposal=None
        if not self.anchor:
            self.one_prev=None; self.one_hint=None
            self.history.pairs.clear()
        self.history.purge(stamp_ns,pose)
        self.diagnostics['confirmed_pairs']=sum(bool(e[2]) for e in self.history.pairs)
        self.was_crossing=bool(crossing);self.last_pose=tuple(pose)
        self.last_stamp=stamp_ns;self.last_seq=seq
        marks=[]
        for x,y,a,b in shapes:
            if not all(isfinite(z) for z in (x,y,a,b)) or x<.12 or hypot(a,b)<.5: continue
            u,v=_unit(a,b)
            # Orient each undirected dash along forward-to-left progress; allow
            # a modest opposite slope while the vehicle corrects its heading.
            if .766*u+.643*v<0: u,v=-u,-v
            h=atan2(v,u)
            if radians(-38)<=h<=radians(119):
                marks.append((x,y,u,v))
        self.diagnostics['oriented']=len(marks)
        if crossing and self.anchor and len(marks)<=60:
            self.diagnostics['current_matches']=self.history.visible_anchors(
                [_world(m,pose) for m in marks])
        if len(marks)<2:
            return self._weak_or_none(marks,pose,seq,stamp_ns,crossing,'fewer than two oriented dash marks')
        # The geometric cost is bounded on very noisy images (refuse clutter,
        # rather than silently dropping all but a potentially spurious subset).
        if len(marks)>60:return self._none('ambiguous abundance of dash marks')
        marks.sort(key=lambda m:.766*m[0]+.643*m[1])
        # Directed graph over neighbours. A chord must agree with the two axes
        # as well as their mean; isolated crossing marks cannot bridge rows.
        chains=[]; paths=[]
        for j,m in enumerate(marks):
            ends=[((j,),0.)]
            for i in range(j):
                a=marks[i]; dx,dy=m[0]-a[0],m[1]-a[1]; gap=hypot(dx,dy)
                if not .030<=gap<=.175: continue
                step=(dx/gap,dy/gap); turn=_angle(a[2:],m[2:])
                if not -radians(18)<=turn<=radians(54): continue
                e1,e2=abs(_angle(step,a[2:])),abs(_angle(step,m[2:]))
                if max(e1,e2)>radians(37):continue
                middle=_unit(a[2]+m[2],a[3]+m[3])
                e=abs(_angle(step,middle))
                if e>radians(18): continue
                for path,score in chains[i]:
                    if len(path)<12:ends.append((path+(j,),score+.060+.4*gap-.05*e))
            # Keep several paths so a nearby unrelated dash cannot starve a
            # plausible chain. Retain the singleton for a true mid-image start.
            ends.sort(key=lambda e:e[1],reverse=True)
            ends=ends[:4]+([((j,),0.)] if len(ends)>4 else [])
            chains.append(ends); paths.extend((p,s) for p,s in ends if len(p)>=2)
        if not paths:return self._weak_or_none(marks,pose,seq,stamp_ns,crossing,'no tangent-consistent chain')
        anchored=self.anchor is not None
        candidates=[]
        for indices,rank in sorted(paths,key=lambda item:-item[1])[:72]:
            row=[marks[i] for i in indices]
            span=sum(_dist(a,b) for a,b in zip(row,row[1:]))
            if span<.061:continue
            refined=[]
            for i,(x,y,u,v) in enumerate(row):
                a,b=row[max(0,i-1)],row[min(i+1,len(row)-1)]
                chord=_unit(b[0]-a[0],b[1]-a[1])
                # Keep the measured end tangent: a chord through a bend alone
                # would move both ends of the centre curve sideways.
                frac=.25 if i in (0,len(row)-1) else .50
                tu,tv=_unit((1-frac)*u+frac*chord[0],(1-frac)*v+frac*chord[1])
                refined.append((x,y,tu,tv))
            centre=[_offset(m,self.w) for m in refined]; world=[_world(m,pose) for m in centre]
            measured=[_world(m,pose) for m in refined]
            # As a new bend must originate in our lane, an outer or adjacent
            # line displaced outward as though it were an inner line fails here.
            lead=_lead(centre) if not crossing or not anchored else None
            association='current row'
            if not anchored:
                association='entry row'
                x0,y0,u,v=centre[0];h0=atan2(v,u)
                if not (-.045<=y0<=.120 and -.02<=x0<=.66
                        and -radians(15)<=h0<=radians(54)):continue
                delta=_angle(refined[0][2:],refined[-1][2:])
                if delta<radians(5) or max(atan2(m[3],m[2]) for m in refined)<radians(13):continue
                # When our nearest centre is considerably to the left, require
                # a common tangent-to-approach estimate from multiple marks.
                if y0>.065 and lead is None:continue
                rank-=.20*abs(y0)
            elif not _agrees(world,self.anchor[0]):
                if (not crossing or self.anchor_pose is None
                        or _dist(pose,self.anchor_pose)>.42):
                    continue
                hits=self.history.matching_indices(measured)
                if len(hits)>=2:
                    if not self.history.compatible(measured,hits):continue
                    association='same measured pair from this approach'
                else:
                    tail=self.anchor[0][-1]
                    is_continuation=_joins_tail(world,tail,self.w)
                    hint=self.one_hint
                    if (not is_continuation and hint and 0<stamp_ns-hint[1]<=900_000_000
                            and _dist(tail,world[0])<=.20):
                        is_continuation=_joins_tail(world,hint[0],self.w)
                    if not is_continuation:continue
                    association='connected new end'
                    rank-=.045  # prefer measured overlap
            if any((b[0]-a[0])*a[2]+(b[1]-a[1])*a[3]<=.004
                   for a,b in zip(centre,centre[1:])):continue
            candidates.append((rank,world,refined,indices,lead,span,association))
        if not candidates:
            why='no chain continuous with prior' if anchored else 'no left bend rooted at approach'
            return self._weak_or_none(marks,pose,seq,stamp_ns,crossing,why)
        candidates.sort(key=lambda k:-k[0])
        rank,world,row,inds,lead,span,association=candidates[0]
        for sc,other,_,ind,_,_,_ in candidates[1:]:
            if rank-sc>.045:break
            if not (_agrees(other,world) or _agrees(world,other)):
                return self._none('ambiguous left inner boundary')
        # A distinct neighbouring camera frame must confirm initial entry or
        # reacquisition. An unconfirmed observation can never refresh blind travel.
        prior=self.proposal
        self.proposal=(world,seq,stamp_ns)
        if (not prior or seq!=prior[1]+1 or not 0<stamp_ns-prior[2]<=600_000_000
                or not _agrees(world,prior[0])):
            self.last_reason='awaiting independent matching frame';return None
        self.anchor=self.proposal;self.anchor_pose=tuple(pose)
        self.diagnostics['association']=association
        self.one_prev=None;self.one_hint=None
        outer=[_offset(m,2*self.w) for m in row]
        n_outer=0
        for i,m in enumerate(marks):
            if i in inds:continue
            d,a=_projection(m,outer,.035)
            if d<.023 and a<radians(26):n_outer+=1
        wi=[_world(m,pose) for m in row]
        self.history.register(wi,seq,stamp_ns,pose)
        self.diagnostics['confirmed_pairs']=sum(bool(e[2]) for e in self.history.pairs)
        self.last_reason='observed inner boundary'
        return {'points_odom':[list(m[:2]) for m in world],
                'inner_odom':[list(m[:2]) for m in wi],
                'tangents_odom':[list(m[2:]) for m in world],
                'n_inner':len(inds),'n_outer':n_outer,'seq':int(seq),
                'frame_time_ns':int(stamp_ns),'span_m':round(span,4),
                'entry_lead_m':None if lead is None else round(lead,4)}
