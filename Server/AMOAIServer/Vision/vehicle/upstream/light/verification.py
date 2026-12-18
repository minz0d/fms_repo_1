"""Tail strip plausibility and explicit separation from vehicle-presence confirmation."""

import cv2
import numpy as np


def iou(a, b):
    a = np.asarray(a, float)
    b = np.asarray(b, float)
    inter = np.maximum(0, np.minimum(a[2:], b[2:]) - np.maximum(a[:2], b[:2])).prod()
    return float(
        inter / ((a[2:] - a[:2]).prod() + (b[2:] - b[:2]).prod() - inter + 1e-6)
    )


class TailLightVerifier:
    def __init__(self):
        self.history = {}
        self.next_id = 1

    def verify(
        self, image, detections, timestamp, vehicle_boxes=None, traffic_boxes=None
    ):
        vehicle_boxes = vehicle_boxes or []
        traffic_boxes = traffic_boxes or []
        results = []
        used = set()
        self.history = {
            k: v for k, v in self.history.items() if timestamp - v['time'] <= 0.65
        }
        for item in sorted(detections, key=lambda d: d['confidence'], reverse=True):
            box = np.array(item['box'], float)
            w, h = box[2:] - box[:2]
            if h < 3 or w < 8 or not 1.8 < w / h < 8:
                continue
            if any(iou(box, t) > 0.35 for t in traffic_boxes):
                continue
            x1, y1, x2, y2 = np.rint(box).astype(int)
            pad = max(2, int(h * 0.3))
            H, W = image.shape[:2]
            surround = image[
                max(0, y1 - pad) : min(H, y2 + pad), max(0, x1 - pad) : min(W, x2 + pad)
            ]
            if surround.size == 0:
                continue
            gray = cv2.cvtColor(surround, cv2.COLOR_BGR2GRAY)
            dark_fraction = float((gray < 85).mean())
            edges = cv2.Canny(gray, 40, 100)
            structure = float((edges > 0).mean())
            candidates = [
                (iou(box, v['box']), k)
                for k, v in self.history.items()
                if k not in used
            ]
            match = max(candidates, default=(0, None))
            track = match[1] if match[0] > 0.15 else self.next_id
            if track == self.next_id:
                self.next_id += 1
            old = self.history.get(track)
            duration = timestamp - old['start'] if old else 0.0
            inside = False
            for vehicle in vehicle_boxes:
                cx, cy = (box[:2] + box[2:]) / 2
                if vehicle[0] <= cx <= vehicle[2] and vehicle[1] <= cy <= vehicle[3]:
                    inside = True
            if dark_fraction < 0.08 or structure < 0.015:
                continue
            self.history[track] = {
                'box': box,
                'time': timestamp,
                'start': old['start'] if old else timestamp,
            }
            used.add(track)
            result = dict(item)
            result.update(
                track_id=track,
                tail_evidence='temporally_supported'
                if duration >= 0.1
                else 'candidate',
                vehicle_confirmed=inside,
                verification={
                    'dark_surround_fraction': dark_fraction,
                    'edge_fraction': structure,
                    'history_duration_s': duration,
                },
            )
            results.append(result)
        return results
