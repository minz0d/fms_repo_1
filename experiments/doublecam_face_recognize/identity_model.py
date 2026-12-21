"""Local identity experiment; this does not authorize production sessions."""

import hashlib
from typing import Any

import cv2

from face_database import normalized
from settings import ROOT


class IdentityModel:
    def __init__(self) -> None:
        fd = ROOT / 'models/face_detection_yunet_2023mar.onnx'
        fr = ROOT / 'models/face_recognition_sface_2021dec.onnx'
        self.model_sha = hashlib.sha256(fr.read_bytes()).hexdigest()
        self.detector = cv2.FaceDetectorYN_create(
            str(fd), '', (640, 480), 0.9, 0.3, 5000
        )
        self.recognizer = cv2.FaceRecognizerSF_create(str(fr), '')

    def extract(self, frame: Any) -> Any:
        """Return normalized feature, face box and quality reason; reject ambiguous input."""
        self.detector.setInputSize(tuple(frame.shape[1::-1]))
        _, faces = self.detector.detect(frame)
        if faces is None or len(faces) == 0:
            return None, None, 'NO_FACE'
        if len(faces) != 1:
            return None, None, 'ONE_PERSON_ONLY'
        face = faces[0]
        x, y, width, height = face[:4]
        if min(width, height) < 90:
            return None, face, 'MOVE_CLOSER'
        ih, iw = frame.shape[:2]
        if x < 2 or y < 2 or x + width > iw - 2 or y + height > ih - 2:
            return None, face, 'KEEP_WHOLE_FACE_IN_VIEW'
        aligned = self.recognizer.alignCrop(frame, face)
        sharpness = cv2.Laplacian(
            cv2.cvtColor(aligned, cv2.COLOR_BGR2GRAY), cv2.CV_64F
        ).var()
        if sharpness < 20:
            return None, face, 'HOLD_STILL_OR_ADD_LIGHT'
        feature = self.recognizer.feature(aligned).copy()
        return normalized(feature), face, 'FACE_READY'
