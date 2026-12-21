"""Return observations for the selected front vehicle in the original JPEG."""
from collections import OrderedDict
from pathlib import Path
from time import monotonic

import cv2
import numpy as np

from common.vision_http import VisionServer
from .ranging.bbox_ground_range import estimate_bbox_range
from .ranging.project import Projector
from .upstream.pipeline import Config, FrontVehiclePipeline, Models

ROOT = Path(__file__).resolve().parent


class VehicleVision:
    def __init__(self):
        self.config = Config.read(ROOT / "upstream/config.json")
        self.models = Models(ROOT / "models/pinky_vehicle.onnx",
                            ROOT / "models/pinky_light.onnx", self.config, device="cpu")
        self.projector = Projector()
        self.streams = OrderedDict()
        cv2.setNumThreads(1)

    def stream(self, robot_id, stamp):
        # A one-shot legacy upload has no capture time or persistent track.
        if robot_id is None:
            return FrontVehiclePipeline(self.config, self.models)
        now = monotonic()
        session = self.streams.pop(robot_id, None)
        if session is None or now - session[0] > 5.0:
            pipeline = FrontVehiclePipeline(self.config, self.models)
        else:
            pipeline = session[1]
        self.streams[robot_id] = (now, pipeline)
        if len(self.streams) > 16:
            self.streams.popitem(last=False)
        if pipeline.state.last_stamp is not None and stamp <= pipeline.state.last_stamp:
            raise ValueError("Out-of-order vehicle observation")
        return pipeline

    def __call__(self, jpeg, robot_id, frame_id):
        image = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)
        if image is None:
            raise ValueError("Undecodable JPEG")
        stamp = int(frame_id[16:], 16) / 1e9 if robot_id is not None else monotonic()
        observation = self.stream(robot_id, stamp).process(image, stamp)
        box = observation["vehicle_bbox"]
        measurement = None
        if box is None:
            range_status = "no_target"
        elif tuple(image.shape[1::-1]) != self.projector.size:
            range_status = "resolution_mismatch"
        else:
            measurement = estimate_bbox_range(self.projector, box)
            range_status = "estimated" if measurement else "invalid_projection"

        gap = measurement["front_bumper_gap_cm"] if measurement else None
        return {"mock": False, "vehicle": {
            "status": "detected" if box is not None else "no_target",
            "detections": observation["vehicles"],
            "target_id": observation["vehicle_id"] if box is not None else None,
            "bbox_xyxy": box,
            "taillight_state": observation["taillight_state"],
            "taillight_confidence": observation["taillight_confidence"],
            "taillight_bbox_xyxy": observation["taillight_bbox"],
            "taillight_valid": observation["observation_valid"],
            "range_status": range_status,
            "front_bumper_gap_cm": gap,
            "distance_m": gap / 100 if gap is not None else None,
            "calibration_id": self.projector.g.id,
        }}


if __name__ == "__main__":
    with VisionServer(("0.0.0.0", 8000), "vehicle-perception", 3, VehicleVision()) as server:
        server.serve_forever()
