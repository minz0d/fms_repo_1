"""Short-lived measured route support from this V2L mission's own camera.
There is no prediction, map, file input, actuator, or permission to drive here.
A stored strip never produces an observation without a new, matching camera row.
"""
from collections import deque
from math import atan2, cos, dist, hypot, isfinite, radians, sin

def _wrap(a):
    return atan2(sin(a),cos(a))

def _row(obs):
    marks, centres, tangents=(obs.get(k,[]) for k in ('inner_odom','points_odom','tangents_odom'))
    if not 2<=len(marks)==len(centres)==len(tangents)<=12:
        return ()
    result=[]
    for m,c,t in zip(marks,centres,tangents):
        if (len(m)!=2 or len(c)!=2 or len(t)!=2 or not all(map(isfinite,(*m,*c,*t)))
                or not .9<=hypot(*t)<=1.1):
            return ()
        result.append((*m,*c,atan2(t[1],t[0])))
    return tuple(result)

def _matches(a,b):
    # One-to-one ordered physical identities, using the painted centres,
    # with their local direction and normal separation checked independently.
    pairs=[]; j0=0
    for i,p in enumerate(a):
        h=p[4]; u,v=cos(h),sin(h)
        possible=[]
        for j in range(j0,len(b)):
            q=b[j]; dx,dy=q[0]-p[0],q[1]-p[1]
            ee=abs(u*dx+v*dy); nn=abs(-v*dx+u*dy)
            dh=abs(_wrap(h-q[4]))
            if ee<=.038 and nn<=.024 and dh<=radians(26):
                possible.append((ee**2+2*nn**2+.00025*dh**2,j))
        if possible:
            j=min(possible)[1];pairs.append((i,j));j0=j+1
    return pairs

def _seam(a,b):
    dx,dy=b[2]-a[2],b[3]-a[3]
    if not .028<=hypot(dx,dy)<=.17: return False
    chord=atan2(dy,dx)
    return max(abs(_wrap(chord-a[4])),abs(_wrap(chord-b[4]))) <= radians(42)

def _common_conflict(a,b):
    """Competing measured tails must agree over their common arc length."""
    def stations(row):
        s=0.;p=row[0];out=[(0.,p)]
        for q in row[1:]:
            s+=dist(p[2:4],q[2:4]);out.append((s,q));p=q
        return out
    aa,bb=stations(a),stations(b); span=min(aa[-1][0],bb[-1][0])
    def sample(arr,s):
        for (i,p),(j,q) in zip(arr,arr[1:]):
            if j>=s and j>i:
                f=(s-i)/(j-i);return (p[2]+f*(q[2]-p[2]),p[3]+f*(q[3]-p[3]),
                                         p[4]+f*_wrap(q[4]-p[4]))
        return tuple(arr[-1][1][2:])
    for k in range(1,int(span/.04)+1):
        p,q=sample(aa,k*.04),sample(bb,k*.04)
        if dist(p[:2],q[:2])>.052 or abs(_wrap(p[2]-q[2]))>radians(33):
            return True
    return False

class MeasuredSupport:
    def __init__(self):
        self.reset()
    def reset(self):
        self.rows=deque(maxlen=90); self.previous=None; self.last_pose=None
        self.last_seq=None; self.last_stamp=None
    def observe(self,obs,pose,seq,stamp_ns):
        """Return extra measured knots only as a supplement to verified *current* marks."""
        if self.last_pose is not None and (dist(pose[:2],self.last_pose[:2])>.18 or
                abs(_wrap(pose[2]-self.last_pose[2]))>radians(40)):
            self.reset()
        if ((self.last_seq is not None and seq<=self.last_seq) or
                (self.last_stamp is not None and stamp_ns<=self.last_stamp)):
            return None
        self.last_pose=tuple(pose)
        self.last_seq,self.last_stamp=seq,stamp_ns
        while self.rows and (stamp_ns-self.rows[0][1]>9_000_000_000 or
                             stamp_ns<self.rows[0][1]):
            self.rows.popleft()
        live=_row(obs) if obs else ()
        if not live:
            self.previous=None
            return None
        prev=self.previous
        self.previous=(live,seq,stamp_ns)
        options=[]
        for old,ts,op in self.rows:
            if dist(op[:2],pose[:2])>.70:
                continue
            pp=_matches(live,old)
            if len(pp)<2 or pp[0][0]!=0 or pp[-1][0]!=len(live)-1:continue
            if dist(live[pp[0][0]][:2],live[pp[-1][0]][:2])<.055: continue
            i,j=pp[0][1],pp[-1][1]
            # Keep the more accurate current measurements over the whole shared span.
            # Never infer a knot from odometry, extend a tangent, or concatenate memories.
            pre=list(old[:i]);post=list(old[j+1:])
            while pre and dist(pre[0][2:4],live[0][2:4])>.20: pre.pop(0)
            while post and dist(post[-1][2:4],live[-1][2:4])>.33: post.pop()
            if pre and not _seam(pre[-1],live[0]):pre=[]
            if post and not _seam(live[-1],post[0]):post=[]
            if not pre and not post:continue
            far=dist(live[-1][2:4],post[-1][2:4]) if post else 0.
            near=dist(live[0][2:4],pre[0][2:4]) if pre else 0.
            options.append((far+.12*near-.0015*((stamp_ns-ts)*1e-9),ts,pre,post))
        if prev and seq==prev[1]+1 and 0<stamp_ns-prev[2]<=550_000_000:
            # Only store contiguous runs of two or more independent repeat sightings.
            run=[]
            for i,j in _matches(live,prev[0]):
                if run and (i!=run[-1][0]+1 or j!=run[-1][1]+1):
                    if len(run)>=2:self.rows.append((tuple(live[n] for n,_ in run),stamp_ns,tuple(pose)))
                    run=[]
                run.append((i,j))
            if len(run)>=2:self.rows.append((tuple(live[n] for n,_ in run),stamp_ns,tuple(pose)))
        if not options:return None
        options.sort(key=lambda o:(o[0],o[1]),reverse=True)
        _,ts,pre,post=options[0]
        if post and any(_common_conflict([live[-1]]+post,[live[-1]]+z[3]) for z in options[1:] if z[3]):
            post=[]
        if pre and any(_common_conflict([live[0]]+pre[::-1],[live[0]]+z[2][::-1]) for z in options[1:] if z[2]):
            pre=[]
        if not pre and not post:return None
        return dict(knots=[list(z[2:]) for z in (*pre,*live,*post)],
                    live=len(live),before=len(pre),after=len(post),
                    memory_age_s=round((stamp_ns-ts)*1e-9,3),source_frame_ns=ts)
