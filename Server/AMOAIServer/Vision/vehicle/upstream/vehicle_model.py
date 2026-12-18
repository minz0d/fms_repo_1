"""Pinky vehicle ONNX runtime from the trained detector handoff."""

import time

import cv2
import numpy as np
import onnxruntime as ort


class PinkyDetector:
    def __init__(self, model, device='cpu', conf=0.25, iou=0.5):
        self.conf, self.iou = conf, iou
        options = ort.SessionOptions()
        options.intra_op_num_threads = 4
        providers = ['CPUExecutionProvider']
        if device == 'cuda':
            if hasattr(ort, 'preload_dlls'):
                ort.preload_dlls(directory='')
            if 'CUDAExecutionProvider' not in ort.get_available_providers():
                raise RuntimeError('CUDA provider unavailable')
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
        self.session = ort.InferenceSession(
            str(model), sess_options=options, providers=providers
        )
        if (
            device == 'cuda'
            and 'CUDAExecutionProvider' not in self.session.get_providers()
        ):
            raise RuntimeError('CUDA session failed; refusing silent CPU fallback')
        inp = self.session.get_inputs()[0]
        self.name = inp.name
        if inp.shape != [1, 3, 640, 640] or inp.type != 'tensor(float)':
            raise ValueError('Expected static float32 NCHW640 YOLOv8 model')
        self.providers = self.session.get_providers()

    @staticmethod
    def prepare(image):
        h, w = image.shape[:2]
        ratio = min(640 / w, 640 / h)
        nw, nh = round(w * ratio), round(h * ratio)
        resized = (
            cv2.resize(image, (nw, nh), interpolation=cv2.INTER_LINEAR)
            if (nw, nh) != (w, h)
            else image
        )
        left = round((640 - nw) / 2 - 0.1)
        top = round((640 - nh) / 2 - 0.1)
        padded = cv2.copyMakeBorder(
            resized,
            top,
            640 - nh - top,
            left,
            640 - nw - left,
            cv2.BORDER_CONSTANT,
            value=(114, 114, 114),
        )
        blob = (
            np.ascontiguousarray(
                padded[:, :, ::-1].transpose(2, 0, 1)[None], dtype=np.float32
            )
            / 255.0
        )
        return blob, ratio, left, top

    def decode(self, raw, shape, ratio, left, top):
        pred = np.asarray(raw)[0]
        if pred.shape[0] == 5:
            pred = pred.T
        if pred.shape[1] != 5:
            raise ValueError('Expected one-class YOLOv8 output [1,5,8400]')
        selected = pred[pred[:, 4] >= self.conf]
        if not len(selected):
            return []
        xywh = selected[:, :4].copy()
        xywh[:, :2] -= xywh[:, 2:] / 2
        indices = cv2.dnn.NMSBoxes(
            xywh.tolist(), selected[:, 4].tolist(), self.conf, self.iou
        )
        output = []
        for index in np.asarray(indices).reshape(-1):
            x, y, w, h = xywh[index]
            box = np.array([x, y, x + w, y + h], np.float64)
            box[[0, 2]] = (box[[0, 2]] - left) / ratio
            box[[1, 3]] = (box[[1, 3]] - top) / ratio
            box = np.clip(box, [0, 0, 0, 0], [shape[1], shape[0], shape[1], shape[0]])
            if box[2] <= box[0] or box[3] <= box[1]:
                continue
            output.append(
                {
                    'class_id': 0,
                    'class_name': 'pinky_vehicle',
                    'confidence': float(selected[index, 4]),
                    'bbox_xyxy': box.tolist(),
                }
            )
        return output

    def predict(self, image):
        t0 = time.perf_counter()
        blob, ratio, left, top = self.prepare(image)
        t1 = time.perf_counter()
        raw = self.session.run(None, {self.name: blob})[0]
        t2 = time.perf_counter()
        detections = self.decode(raw, image.shape, ratio, left, top)
        t3 = time.perf_counter()
        return detections, {
            'preprocess_ms': (t1 - t0) * 1000,
            'inference_ms': (t2 - t1) * 1000,
            'postprocess_ms': (t3 - t2) * 1000,
            'total_ms': (t3 - t0) * 1000,
        }
