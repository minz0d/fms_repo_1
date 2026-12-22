"""Read the V2 worker's existing output. No ROS publishers or shared file writes."""
from collections import OrderedDict
from pathlib import Path
import json
import os
import time

from .bus import FRAME, MOVEMENTS, MAX_AGE_NS, VOTES

COLORS = {'RED': (73, 79, 255), 'YELLOW': (45, 210, 255),
          'GREEN': (119, 225, 68), 'OFF': (245, 207, 123), 'UNKNOWN': (183, 183, 183)}


def read_doc(path):
    try:
        obj = json.loads(path.read_bytes())
        return obj if isinstance(obj, dict) else {}
    except (OSError, ValueError, RecursionError):
        return {}


class LampFrames:
    def __init__(self):
        self.reset()

    def reset(self, stage=None, lane=None):
        self.stage, self.head = stage, MOVEMENTS.get(lane)
        self.root = self.sample = None
        self.next_search = 0.
        self.files = {}
        self.frames = OrderedDict()

    def poll(self):
        if not self.head or not self.stage or self.stage.startswith('preview-'):
            return
        if self.root is None:
            if time.monotonic() < self.next_search:
                return
            self.next_search = time.monotonic() + .15
            for folder in Path('/dev/shm').glob('g3-z26-light.*'):
                if folder.is_symlink() or folder.stat().st_uid != os.getuid():
                    continue
                req = read_doc(folder/'request')
                if req.get('stage') == self.stage and MOVEMENTS.get(req.get('lane')) == self.head:
                    self.root = folder
                    break
            if self.root is None:
                return
        # Both files are replaced atomically by the existing camera and detector.
        for name in ('latest', 'decision'):
            path = self.root/name
            try:
                stat = path.stat()
                key = stat.st_ino, stat.st_mtime_ns
                if self.files.get(name) == key or stat.st_size > 2_000_000:
                    continue
                data = path.read_bytes()
                self.files[name] = key
            except OSError:
                continue
            if name == 'latest':
                if len(data) > FRAME.size:
                    self.frames[FRAME.unpack_from(data)] = data[FRAME.size:]
                    while len(self.frames) > 16:
                        self.frames.popitem(last=False)
                continue
            d = json.loads(data)
            if (not isinstance(d,dict) or d.get('stage') != self.stage or d.get('head') != self.head
                    or d.get('color') not in COLORS or type(d.get('stamp')) is not int
                    or type(d.get('capture')) is not int or type(d.get('count')) is not int):
                continue
            self.sample = d

    def snapshot(self, stamp):
        if not self.head:
            return None, None
        d = self.sample
        now = time.time_ns()
        if not d or not 0 <= now-d['stamp'] <= MAX_AGE_NS or abs(stamp-d['stamp']) > MAX_AGE_NS:
            return dict(head=self.head, color='UNKNOWN', reason='NO_FRESH_RESULT', matched=False), None
        if d['color'] == 'GREEN':
            stamps = d.get('green_stamps')
            if not stamps or not 0 <= now-stamps[0] <= MAX_AGE_NS:
                return dict(head=self.head, color='UNKNOWN', reason='NO_FRESH_GREEN', matched=False), None
        raw = self.frames.get((d['stamp'], d['capture']))
        return dict(d, matched=raw is not None, offset_ms=round((stamp-d['stamp'])/1e6,1)), raw


def compose(cv2, np, image, row, jpeg):
    # Keep the original 640x480 guide image intact. The guide has a processing
    # timestamp, not the camera stamp, so only draw on the exact detector JPEG.
    canvas = np.empty((480,1024,3),np.uint8)
    canvas[:,:640] = image
    panel = canvas[:,640:]
    panel[:] = (33,25,18)
    white, muted = (251,247,245), (189,172,156)
    def label(x,y,value,size=.5,color=white,w=1):
        cv2.putText(panel,str(value), (x,y), cv2.FONT_HERSHEY_SIMPLEX,size,color,w,cv2.LINE_AA)
    def rule(y):
        cv2.line(panel,(16,y),(368,y),(66,56,43),1)
    light = row.get('lamp') or {}
    state = light.get('color','UNKNOWN')
    color = COLORS.get(state,muted)
    label(16,26,'PINKY   /   V2 SIGNAL',.5,muted)
    label(310,26,light.get('head','--'),.55,white,1)
    rule(39)
    label(16,73,state if light else 'STANDBY',.84,color if light else muted,2)
    if state in VOTES:
        label(265,72,str(light.get('count',0))+' / '+str(VOTES[state]),.76,color,2)
    box = light.get('box')
    src = cv2.imdecode(np.frombuffer(jpeg,np.uint8),cv2.IMREAD_COLOR) if jpeg else None
    if src is not None and src.shape[:2] == (480,640):
        # All vehicle signal windows fit in the top 320 rows. Show full frame
        # for context then magnify the matched housing without distorting it.
        mini = cv2.resize(src,(352,264),interpolation=cv2.INTER_AREA)
        if (isinstance(box,list) and len(box)==4 and all(type(x) is int for x in box)
                and 0<=box[0]<box[2]<=640 and 0<=box[1]<box[3]<=480):
            a,b,c,d=box
            pt1,pt2=(round(a*.55),round(b*.55)),(round(c*.55),round(d*.55))
            cv2.rectangle(mini,pt1,pt2,(9,9,9),4)
            cv2.rectangle(mini,pt1,pt2,color,2)
            crop=src[max(0,b-3):min(480,d+3),max(0,a-3):min(640,c+3)]
            scale=min(186/crop.shape[1],65/crop.shape[0])
            crop=cv2.resize(crop,(max(1,round(crop.shape[1]*scale)),max(1,round(crop.shape[0]*scale))))
            h,w=crop.shape[:2]
            panel[363:363+h,16:16+w]=crop
            label(218,384,'FIXTURE',.44,muted)
            label(218,409,f'{c-a} x {d-b} px',.52)
            light['box_drawn']=True
        else:
            label(16,393,'No verified box',.58,muted)
        panel[87:351,16:368]=mini
    else:
        label(16,152,'Waiting for matching frame' if light else 'No active signal stage',.59,muted)
        label(16,203,str(row.get('mode',''))[:23],.70)
        label(16,236,str(row.get('state',''))[:33],.51,muted)
        if light and jpeg:
            light['matched']=False
    rule(441)
    label(16,465,str(light.get('reason') or 'G3  /  CAMERA')[:43],.43,muted)
    return canvas
