"""Host-side V2. The worker reads the latest original JPEG, never motor topics."""
import os
import time
from collections import deque
from pathlib import Path
import cv2
import numpy as np
if __package__:
    from .inference import SignalDetector
    from .fixture import Fixture, iou
    from .bus import ROOT, FRAME, MOVEMENTS, MAX_AGE_NS, VOTES, send, read
else:
    from inference import SignalDetector
    from fixture import Fixture, iou
    from bus import ROOT, FRAME, MOVEMENTS, MAX_AGE_NS, VOTES, send, read

# N approach has a head near x=500 and a separate lamp at x=610.
# In f17_features, both E and W heads lie 547.5 mm ahead of the stop
# line and 150 mm to the driver’s right. Verify E on the physical track.
WINDOW = {
    "TL-N": (168, 0, 550, 310),
    "TL-W": (262, 0, 632, 310),
    "TL-E": (262, 0, 632, 310),
}


def stationary_wait(request, stamp, now):
    since, latest = request.get("stationary_since"), request.get("stationary_ns")
    return (request.get("lane") == "x_n_e" and type(since) is int and type(latest) is int
            and request["after"] <= since <= stamp and since <= latest
            and 0 <= now - latest <= MAX_AGE_NS)


class Votes:
    """Retain only consecutive detections of the same green lamp."""
    def __init__(self):
        self.stamps = deque(maxlen=VOTES["GREEN"])
        self.prior_box = None

    def update(self, stamp, color, reason, box):
        if not box or color != "GREEN" or reason != "V2_GREEN_COLOR_GREEN":
            self.stamps.clear()
            self.prior_box = None
            return 0
        if self.stamps and (stamp <= self.stamps[-1] or iou(self.prior_box, box) < .4):
            self.stamps.clear()
        while self.stamps and stamp - self.stamps[0] > MAX_AGE_NS:
            self.stamps.popleft()
        self.stamps.append(stamp)
        self.prior_box = box
        return len(self.stamps)


def run():
    detector = SignalDetector(Path(__file__).parent / "assets", os.getenv("G3_LAMP_DEVICE", "cpu"))
    # Populate predictor caches without touching a camera or ROS.
    detector.infer_frame(np.zeros((480, 640, 3), dtype=np.uint8))
    print("[V2] READY 640x480 | TL-N left/right | TL-W and TL-E straight", flush=True)
    send("ready", {"pid": os.getpid()})
    stage, last, capture = "", 0, 0
    notice = None
    while True:
        request = read("request")
        head = MOVEMENTS.get(request.get("lane"))
        if not head or not request.get("stage"):
            time.sleep(.02)
            continue
        if stage != request["stage"]:
            stage = request["stage"]
            fixture = Fixture(WINDOW[head], lane=request["lane"], thresholds=detector.thresholds)
            stationary_since = None
            last, capture = 0, 0
            counter = Votes()
            notice = None
        try:
            raw = (ROOT / "latest").read_bytes()
        except OSError:
            time.sleep(.01)
            continue
        if len(raw) <= FRAME.size:
            time.sleep(.005)
            continue
        t, seq = FRAME.unpack_from(raw)
        if (t <= last or seq <= capture or t < request["after"] or
                not 0 <= time.time_ns()-t <= MAX_AGE_NS):
            time.sleep(.006)
            continue
        last, capture = t, seq
        raw_box = raw_reason = None
        try:
            img = cv2.imdecode(np.frombuffer(raw, np.uint8, offset=FRAME.size), cv2.IMREAD_COLOR)
            if img is None or img.shape[:2] != (480,640):
                raise ValueError("requires 640x480")
            hits = detector.infer_frame(img)
            stationary = False
            if fixture.north:
                # The controller may have revoked the stationary hint while
                # inference was running. Never join two separate stops.
                latest = read("request")
                stationary = (latest.get("stage") == stage and
                              stationary_wait(latest, t, time.time_ns()))
                since = latest.get("stationary_since") if stationary else None
                if since != stationary_since:
                    fixture.reset_geometry()
                    stationary_since = since
            _, color, box, reason = fixture.observe(img, hits, t, stationary=stationary)
            raw_box, raw_reason = fixture.raw_box, fixture.raw_reason
        except Exception as exc:
            fixture.reset_geometry()
            color, box, reason = "UNKNOWN", None, "V2_ERROR_" + type(exc).__name__
        if not 0 <= time.time_ns() - t <= MAX_AGE_NS:
            fixture.reset_geometry()
            color, reason = "UNKNOWN", "INFERENCE_STALE"
        votes = counter.update(t, color, reason, box)
        send("decision", dict(stage=stage, head=head, capture=seq, stamp=t, color=color,
                              reason=reason, box=box, raw_box=raw_box,
                              raw_reason=raw_reason, count=votes,
                              green_stamps=list(counter.stamps)))
        label = (color, votes, reason)
        if notice != label:
            tag = "V2 preview" if stage.startswith("preview-") else "V2"
            original = f" raw_box={raw_box} {raw_reason}" if raw_reason else ""
            print(f"[{tag}] {head} {color} green={votes}/{VOTES['GREEN']} {reason} box={box}{original}", flush=True)
            notice = label


if __name__ == "__main__":
    try:
        run()
    except KeyboardInterrupt:
        pass
