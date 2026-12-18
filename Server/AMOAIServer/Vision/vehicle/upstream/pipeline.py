"""Pair existing body and light models with the selected vehicle's time state."""

import hashlib
import json
import math
from dataclasses import dataclass
from pathlib import Path

import numpy as np
from numpy.typing import NDArray

from interfaces.vehicle_lights import MODEL_LABELS, Light, Timing

from .light.onnx_detector import OnnxDetector
from .light.photometry import observe
from .light.strip_tracker import StripTracker
from .light.verification import TailLightVerifier
from .state_machine import IntentionState
from .targeting import Box, ForwardTracker, Selection, Vehicle, tail_owner
from .vehicle_model import PinkyDetector

type Image = NDArray[np.uint8]
type Detection = dict[str, object]


@dataclass(frozen=True, slots=True)
class Config:
    timing: Timing
    selection: Selection
    body_confidence: float
    body_iou: float
    light_proposal_confidence: float
    photometry_override: float
    model_sha256: dict[str, str]

    @classmethod
    def read(cls, path: Path) -> 'Config':
        data = json.loads(path.read_text(encoding='utf-8'))
        return cls(
            Timing(**data.pop('timing', {})), Selection(**data.pop('selection')), **data
        )

    def verify(self, path: Path, model_name: str) -> None:
        with path.open('rb') as stream:
            found = hashlib.file_digest(stream, 'sha256').hexdigest()
        if found != self.model_sha256[model_name]:
            raise ValueError(f'Digest mismatch for {model_name}')


class Models:
    def __init__(self, vehicle: Path, light: Path, config: Config, device: str) -> None:
        config.verify(vehicle, 'vehicle')
        config.verify(light, 'light')
        self.vehicle = PinkyDetector(
            vehicle, device, conf=config.body_confidence, iou=config.body_iou
        )
        self.light = OnnxDetector(
            light, device, confidence=config.light_proposal_confidence
        )


class FrontVehiclePipeline:
    def __init__(self, config: Config, models: Models) -> None:
        self.config = config
        self.models = models
        self.state = IntentionState(config.timing)
        self.tracker = ForwardTracker(config.selection)
        self.strip = StripTracker()
        self.verifier = TailLightVerifier()

    def process(self, image: Image, stamp: float) -> dict[str, object]:
        """Return frame metadata and all body boxes. Time is in capture seconds."""
        if (
            self.state.last_stamp is not None and stamp <= self.state.last_stamp
        ) or not math.isfinite(stamp):
            raise ValueError('Non-increasing camera time')
        boxes, _ = self.models.vehicle.predict(image)
        h, w = image.shape[:2]
        vehicles, target = self.tracker.update(
            [(_box(v['bbox_xyxy']), float(v['confidence'])) for v in boxes[:16]],
            stamp,
            w,
            h,
        )
        identity = self.tracker.target_id
        visually_lost = (
            self.state.last_seen is not None
            and stamp - self.state.last_seen > self.config.timing.observation_gap_s
        )
        if identity != self.state.target_id or visually_lost:
            self.strip = StripTracker()
            self.verifier = TailLightVerifier()
        lamp = self._observe_light(image, stamp, vehicles, target) if target else None
        observed = (
            MODEL_LABELS.get(lamp['state'], Light.UNKNOWN) if lamp else Light.UNKNOWN
        )
        confidence = float(lamp['confidence']) if lamp else 0.0
        result = self.state.update(stamp, identity, observed, confidence)
        result.update(
            {
                'timestamp_s': stamp,
                'vehicle_bbox': target.box if target else None,
                'vehicle_confidence': target.confidence if target else None,
                'is_target_vehicle': target is not None,
                'distance_m': None,
                'distance_valid': False,
                'distance_source': 'apparent_bbox_height_rank',
                'taillight_bbox': _box(lamp['box']) if lamp else None,
                'taillight_source': lamp.get('detection_source') if lamp else None,
                'target_lost': identity is not None and target is None,
                'vehicles': [
                    {
                        'vehicle_id': v.track_id,
                        'vehicle_bbox': v.box,
                        'vehicle_confidence': v.confidence,
                        'is_target_vehicle': target is not None
                        and v.track_id == target.track_id,
                    }
                    for v in vehicles
                ],
            }
        )
        return result

    def _observe_light(
        self, image: Image, stamp: float, vehicles: list[Vehicle], target: Vehicle
    ) -> Detection | None:
        cfg = self.config.selection

        def belongs(item: Detection) -> bool:
            return tail_owner(_box(item['box']), vehicles, cfg) == target.track_id

        proposals = [p for p in self.models.light.predict(image) if belongs(p)]
        items = [p for p in self.strip.update(image, proposals, stamp) if belongs(p)]
        for item in items:
            state, confidence, _ = observe(
                image, item['box'], housing_visible=item['state'] == 'light_off'
            )
            if state != 'unknown' and confidence >= self.config.photometry_override:
                item['state'] = state
                item['confidence'] = (item['confidence'] + confidence) / 2
        verified = self.verifier.verify(image, items, stamp, [target.box])
        if not verified:
            return None
        best = verified[0]
        if any(
            item['state'] != best['state']
            and best['confidence'] - item['confidence'] < cfg.light_conflict_margin
            for item in verified[1:]
        ):
            return None
        return best


def _box(values: list[float]) -> Box:
    x1, y1, x2, y2 = values
    return float(x1), float(y1), float(x2), float(y2)
