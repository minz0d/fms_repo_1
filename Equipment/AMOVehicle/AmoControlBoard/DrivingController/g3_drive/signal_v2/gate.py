"""Stage-local V2 observations. No ROS, ML imports, route changes or steering."""
from .bus import ROOT, MOVEMENTS, MAX_AGE_NS, VOTES, send, read


class EntryLight:
    def __init__(self):
        self.stage = self.head = None
        self.new_goal()

    def new_goal(self):
        self.trip_wait = self.stage_wait = 0.
        self.wait_started = None
        self.committed = False

    def select(self, stage, lane, now):
        self.close()
        self.stage = stage
        self.lane = lane
        self.head = MOVEMENTS.get(lane)
        self.stationary_since = self.stationary_ns = None
        self.stage_wait = 0.
        self.wait_started = None
        self.committed = False
        self.after = int(now * 1e9)
        self.last_stamp = self.after
        self.color, self.count, self.reason = 'UNKNOWN', 0, 'WAITING_FOR_FRAME'
        self.box = self.raw_box = self.raw_reason = None
        self.age = None
        if self.head:
            send("request", {"stage":stage, "lane":lane, "after":self.after})

    def close(self):
        if self.head:
            self._stop_sampling()
        self.head = None

    @staticmethod
    def _stop_sampling():
        try:
            (ROOT / "request").unlink(missing_ok=True)
        except OSError:
            # Epoch checks ignore old results even if the worker path is lost.
            pass

    def enter(self):
        self.committed = True
        self._stop_sampling()

    def sample(self, now):
        if not self.head or self.committed:
            return
        d = read("decision")
        self.color, self.count, self.reason = "UNKNOWN", 0, "MISSING_OR_STALE"
        self.age = self.box = self.raw_box = self.raw_reason = None
        stamp = d.get("stamp")
        if (d.get("head") != self.head or d.get("stage") != self.stage or type(stamp) is not int
                or stamp < self.last_stamp or stamp < self.after):
            return
        now_ns = int(now * 1e9)
        self.age = round((now_ns - stamp)*1e-9, 4)
        if not 0 <= now_ns - stamp <= MAX_AGE_NS:
            return
        self.last_stamp = stamp
        color = d.get("color")
        if color not in ("GREEN","RED","YELLOW","UNKNOWN","OFF"):
            return
        self.box, self.reason = d.get("box"), d.get("reason")
        self.raw_box, self.raw_reason = d.get("raw_box"), d.get("raw_reason")
        self.color = color
        if color != "GREEN":
            return
        # Re-reading one decision cannot add votes. Even if inference stalls
        # after a green, every frame in its evidence must still be fresh.
        stamps = d.get("green_stamps")
        if not (self.reason == "V2_GREEN_COLOR_GREEN" and isinstance(stamps, list)
                and type(d.get("count")) is int and 1 <= len(stamps) <= VOTES["GREEN"]
                and len(stamps) == d["count"] and stamps[-1] == stamp
                and all(type(t) is int for t in stamps)
                and all(a < b for a, b in zip(stamps, stamps[1:]))
                and stamps[0] >= self.after and now_ns - stamps[0] <= MAX_AGE_NS
                and isinstance(self.box, list) and len(self.box) == 4
                and all(type(v) is int for v in self.box)
                and 0 <= self.box[0] < self.box[2] <= 640
                and 0 <= self.box[1] < self.box[3] <= 480):
            self.color, self.reason = "UNKNOWN", "INVALID_OR_STALE_GREEN"
            return
        self.count = len(stamps)

    @property
    def green(self):
        return bool(self.head and not self.committed and self.color == "GREEN"
                    and self.count == VOTES["GREEN"])

    @property
    def permitted(self):
        return self.green

    def credit(self, now, waiting, *, stationary=None):
        # Give credit only to stationary, confirmed signal waits, never to
        # lost odometry, missing lane geometry, or a stalled turn.
        if waiting and self.wait_started is not None:
            dt = min(.15, max(0.,now-self.wait_started))
            self.stage_wait += dt
            self.trip_wait += dt
        self.wait_started = now if waiting else None
        # Waiting for a guide while green can also be stationary, but should
        # never accrue signal wait credit. Movement revokes the hint immediately.
        if not self.head or self.committed or self.lane != "x_n_e":
            return
        if stationary is None:
            stationary = waiting
        if stationary:
            now_ns = int(now * 1e9)
            if self.stationary_ns is None or not 0 <= now_ns - self.stationary_ns <= MAX_AGE_NS:
                self.stationary_since = now_ns
            self.stationary_ns = now_ns
        elif self.stationary_ns is not None:
            self.stationary_since = self.stationary_ns = None
        else:
            return
        send("request", dict(stage=self.stage, lane=self.lane, after=self.after,
                             stationary_since=self.stationary_since, stationary_ns=self.stationary_ns))

    def info(self):
        if not self.head:
            return {}
        return dict(head=self.head, state=self.color, green_frames=self.count,
                    off_frames=int(self.color == "OFF"),
                    permitted=self.permitted, age_s=self.age,
                    reason=self.reason, box=self.box, raw_box=self.raw_box,
                    raw_reason=self.raw_reason, entered=self.committed,
                    wait_s=round(self.stage_wait,2))
