"""landmarks adapter for the local stereo experiment."""

from typing import Any

import cv2
import numpy as np

from settings import IDS


class Landmarks:
    def __init__(self, model: Any) -> None:
        import mediapipe as mp

        self.mp = mp
        options = mp.tasks.vision.FaceLandmarkerOptions(
            base_options=mp.tasks.BaseOptions(model_asset_path=str(model)),
            running_mode=mp.tasks.vision.RunningMode.IMAGE,
            num_faces=2,
        )
        self.detector = mp.tasks.vision.FaceLandmarker.create_from_options(options)

    def detect(self, frame: Any) -> np.ndarray | None:
        points = self.detect_all(frame)
        return points[IDS] if points is not None else None

    def detect_all(self, frame: Any) -> np.ndarray | None:
        faces = self.detect_faces(frame)
        return faces[0] if len(faces) == 1 else None

    def detect_faces(self, frame: Any) -> list[np.ndarray]:
        rgb = np.ascontiguousarray(cv2.cvtColor(frame, cv2.COLOR_BGR2RGB))
        result = self.detector.detect(
            self.mp.Image(image_format=self.mp.ImageFormat.SRGB, data=rgb)
        )
        height, width = frame.shape[:2]
        # x/y ONLY. MediaPipe z is not measured stereo depth.
        return [
            np.array([[p.x * width, p.y * height] for p in points], np.float64)
            for points in result.face_landmarks
        ]
