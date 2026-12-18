"""YOLOv8 ONNX detection with only OpenCV, NumPy and ONNX Runtime."""

from pathlib import Path

import cv2
import numpy as np
import onnxruntime as ort

from .photometry import NAMES


class OnnxDetector:
    def __init__(self, model=None, device='cpu', confidence=0.25, iou=0.5, threads=2):
        model = model or Path(__file__).resolve().parents[1] / 'models/pinky_light.onnx'
        providers = ['CPUExecutionProvider']
        if device == 'cuda':
            if hasattr(ort, 'preload_dlls'):
                ort.preload_dlls()
            if 'CUDAExecutionProvider' not in ort.get_available_providers():
                raise RuntimeError('CUDA ONNX Runtime provider is unavailable')
            providers = [
                (
                    'CUDAExecutionProvider',
                    {
                        'gpu_mem_limit': str(1200 * 1024**2),
                        'arena_extend_strategy': 'kSameAsRequested',
                    },
                ),
                'CPUExecutionProvider',
            ]
        options = ort.SessionOptions()
        options.intra_op_num_threads = threads
        options.inter_op_num_threads = 1
        self.session = ort.InferenceSession(
            str(model), sess_options=options, providers=providers
        )
        if (
            device == 'cuda'
            and self.session.get_providers()[0] != 'CUDAExecutionProvider'
        ):
            raise RuntimeError(
                'CUDA provider failed to initialize; no silent CPU benchmark'
            )
        self.input = self.session.get_inputs()[0]
        self.size = int(self.input.shape[-1])
        self.confidence = confidence
        self.iou = iou

    def predict(self, image):
        h, w = image.shape[:2]
        scale = min(self.size / w, self.size / h)
        nw, nh = round(w * scale), round(h * scale)
        resized = cv2.resize(image, (nw, nh))
        left = (self.size - nw) // 2
        top = (self.size - nh) // 2
        padded = np.full((self.size, self.size, 3), 114, np.uint8)
        padded[top : top + nh, left : left + nw] = resized
        tensor = (
            np.ascontiguousarray(
                padded[:, :, ::-1].transpose(2, 0, 1)[None], dtype=np.float32
            )
            / 255.0
        )
        raw = self.session.run(None, {self.input.name: tensor})[0][0].T
        classes = raw[:, 4:].argmax(1)
        scores = raw[:, 4:].max(1)
        keep = scores >= self.confidence
        raw = raw[keep]
        classes = classes[keep]
        scores = scores[keep]
        if not len(raw):
            return []
        xywh = raw[:, :4].copy()
        xywh[:, :2] -= xywh[:, 2:] / 2
        xywh[:, 0] = (xywh[:, 0] - left) / scale
        xywh[:, 1] = (xywh[:, 1] - top) / scale
        xywh[:, 2:] /= scale
        # One physical strip has one instantaneous state: suppress cross-class duplicates.
        selected = cv2.dnn.NMSBoxes(
            xywh.tolist(), scores.tolist(), self.confidence, self.iou
        )
        results = []
        for idx in np.asarray(selected).reshape(-1):
            x, y, bw, bh = xywh[idx]
            box = [
                max(0.0, float(x)),
                max(0.0, float(y)),
                min(float(w), float(x + bw)),
                min(float(h), float(y + bh)),
            ]
            if box[2] <= box[0] or box[3] <= box[1]:
                continue
            results.append(
                {
                    'box': box,
                    'class_id': int(classes[idx]),
                    'state': NAMES[classes[idx]],
                    'confidence': float(scores[idx]),
                }
            )
        return results
