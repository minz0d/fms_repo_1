"""Decode each JPEG once for signal, speed-sign and floor perception."""
import os

from common.vision_http import VisionServer
from vision.traffic.floor import ENTRY_ROW, EXIT_ROW, floor_bands
from vision.traffic.inference import SignalDetector, SpeedSignDetector, decode_jpeg


class TrafficRules:
    def __init__(self):
        self.signal = SignalDetector()
        self.sign = SpeedSignDetector()
        self.entry = float(os.getenv("AMO_FLOOR_ENTRY_ROW", ENTRY_ROW))
        self.exit = float(os.getenv("AMO_FLOOR_EXIT_ROW", EXIT_ROW))
        if not 0.50 <= self.entry <= self.exit - 0.09 or self.exit > 0.96:
            raise ValueError("Invalid red floor band positions")

    def __call__(self, jpeg, robot_id=None, frame_id=None):
        image = decode_jpeg(jpeg)
        entry, exit_band = floor_bands(image, self.entry, self.exit)
        return {
            "mock": False,
            "traffic_lights": self.signal.infer_frame(image),
            "speed_signs": self.sign.infer_frame(image),
            "floor": {"entry": entry.state, "exit": exit_band.state},
        }


if __name__ == "__main__":
    with VisionServer(("0.0.0.0", 8000), "traffic-rules", 2, TrafficRules()) as server:
        server.serve_forever()
