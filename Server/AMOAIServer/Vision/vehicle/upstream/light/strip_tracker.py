"""Bounded optical-flow recovery of a previously detected, still-visible housing."""

import cv2
import numpy as np

from .photometry import NAMES, observe
from .verification import iou


class StripTracker:
    def __init__(self, max_anchor_age=2.0):
        self.tracks = {}
        self.next_id = 1
        self.previous = None
        self.previous_time = None
        self.max_age = max_anchor_age

    def update(self, image, predictions, timestamp):
        gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        used = set()
        recovered = []
        if (
            self.previous_time is not None
            and not 0 <= timestamp - self.previous_time <= 0.25
        ):
            self.tracks = {}
        for item in sorted(predictions, key=lambda q: -q['confidence']):
            if item['confidence'] < 0.25:
                continue
            candidates = [
                (iou(item['box'], t['box']), k)
                for k, t in self.tracks.items()
                if k not in used
            ]
            overlap, track = max(candidates, default=(0, None))
            if overlap < 0.15:
                track = self.next_id
                self.next_id += 1
            self.tracks[track] = {
                'box': item['box'],
                'anchor': timestamp,
                'time': timestamp,
            }
            used.add(track)
        for track, old in list(self.tracks.items()):
            if track in used:
                continue
            if self.previous is None or timestamp - old['anchor'] > self.max_age:
                del self.tracks[track]
                continue
            box = np.asarray(old['box'], float)
            x1, y1, x2, y2 = np.rint(box).astype(int)
            mask = np.zeros_like(gray)
            mask[
                max(0, y1 - 7) : min(gray.shape[0], y2 + 7),
                max(0, x1 - 7) : min(gray.shape[1], x2 + 7),
            ] = 255
            pts = cv2.goodFeaturesToTrack(self.previous, 50, 0.01, 2, mask=mask)
            if pts is None or len(pts) < 4:
                if timestamp - old['time'] > 0.2:
                    del self.tracks[track]
                continue
            nxt, st, _ = cv2.calcOpticalFlowPyrLK(
                self.previous, gray, pts, None, winSize=(21, 21), maxLevel=3
            )
            back, st2, _ = cv2.calcOpticalFlowPyrLK(
                gray, self.previous, nxt, None, winSize=(21, 21), maxLevel=3
            )
            good = (
                (st[:, 0] > 0)
                & (st2[:, 0] > 0)
                & (np.linalg.norm(back - pts, axis=2)[:, 0] < 1.0)
            )
            if good.sum() < 4:
                if timestamp - old['time'] > 0.2:
                    del self.tracks[track]
                continue
            mat, _ = cv2.estimateAffinePartial2D(
                pts[good], nxt[good], method=cv2.RANSAC, ransacReprojThreshold=1.5
            )
            if mat is None:
                if timestamp - old['time'] > 0.2:
                    del self.tracks[track]
                continue
            scale = np.linalg.norm(mat[:, :2], axis=0).mean()
            if not 0.85 < scale < 1.18:
                if timestamp - old['time'] > 0.2:
                    del self.tracks[track]
                continue
            corners = (
                np.array([[x1, y1, 1], [x2, y1, 1], [x2, y2, 1], [x1, y2, 1]], float)
                @ mat.T
            )
            predicted = np.r_[corners.min(0), corners.max(0)]
            xx1, yy1, xx2, yy2 = np.rint(predicted).astype(int)
            xx1 = max(0, xx1 - 3)
            yy1 = max(0, yy1 - 3)
            xx2 = min(image.shape[1], xx2 + 3)
            yy2 = min(image.shape[0], yy2 + 3)
            patch = image[yy1:yy2, xx1:xx2]
            if patch.size == 0:
                if timestamp - old['time'] > 0.2:
                    del self.tracks[track]
                continue
            h, s, v = cv2.split(cv2.cvtColor(patch, cv2.COLOR_BGR2HSV))
            housing = np.uint8((s < 110) & (v > 65) & (v < 200)) * 255
            # Isolate the long gray face from small metal/bracket patches above it.
            profile = (housing > 0).mean(axis=1)
            if profile.size and profile.max() > 0.45:
                peak = int(profile.argmax())
                low = high = peak
                while low > 0 and profile[low - 1] >= profile.max() * 0.60:
                    low -= 1
                while (
                    high + 1 < len(profile)
                    and profile[high + 1] >= profile.max() * 0.60
                ):
                    high += 1
                housing[:low] = 0
                housing[high + 1 :] = 0
            options = []
            for c in cv2.findContours(
                housing, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE
            )[0]:
                x, y, w, hh = cv2.boundingRect(c)
                candidate = [
                    int(xx1 + x - 1),
                    int(yy1 + y - 1),
                    int(xx1 + x + w + 1),
                    int(yy1 + y + hh + 1),
                ]
                if (
                    hh >= 4
                    and w >= 12
                    and 2.5 < w / hh < 8
                    and cv2.contourArea(c) / (w * hh) > 0.65
                ):
                    options.append((iou(predicted, candidate), candidate))
            overlap, candidate = max(options, default=(0, None))
            if overlap < 0.45:
                if timestamp - old['time'] > 0.2:
                    del self.tracks[track]
                continue
            state, confidence, features = observe(
                image, candidate, housing_visible=True
            )
            if state != 'light_off':
                if timestamp - old['time'] > 0.2:
                    del self.tracks[track]
                continue
            old['box'] = candidate
            old['time'] = timestamp
            recovered.append(
                {
                    'box': candidate,
                    'class_id': NAMES.index(state),
                    'state': state,
                    'confidence': float(min(0.8, 0.68 + good.mean() * 0.1)),
                    'detection_source': 'tracked_visible_housing',
                    'model_anchor_age_s': timestamp - old['anchor'],
                    'photometry': features,
                }
            )
        self.previous = gray
        self.previous_time = timestamp
        result = [
            dict(q, detection_source='yolo')
            for q in predictions
            if not any(
                iou(q['box'], r['box']) > 0.5 and q['confidence'] < 0.25
                for r in recovered
            )
        ]
        return result + recovered
