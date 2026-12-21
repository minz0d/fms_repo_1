"""Detect Pinky traffic signals with YOLO and read their lamp states with OpenCV."""

import argparse
import json
from math import isfinite
import os
from pathlib import Path
import sys
from threading import Thread

import cv2

from compare import LAYOUTS, apply_live_gate, classify_rule, lamp_features, predict_yolo

from models.pinky_signal_state_dataset.prepare import square_crop
from pinky_camera import LiveFrames, decode, open_camera, stop_process


HERE = Path(__file__).resolve().parent
DETECTOR_WEIGHTS = HERE / 'checkpoints/v2-best-epoch-010.pt'


WINDOW = 'Pinky signal state comparison | Q: quit'
NAMES = {'vehicle_signal': 'Car', 'pedestrian_signal': 'Pedestrian'}
LIVE_LAYOUTS = {
    **LAYOUTS,
    'vehicle_signal': (('red', .23, .50), ('yellow', .50, .50), ('green', .77, .50)),
}


def compare_frame(image, detector, classifier, thresholds):
    result, = detector.predict(image, imgsz=640, conf=0.30, device='cpu', verbose=False)
    boxes = result.boxes.xyxy.tolist()
    classes = result.boxes.cls.int().tolist()
    scores = result.boxes.conf.tolist()
    detections = []
    crops = []
    for box, class_id, score in zip(boxes, classes, scores):
        kind = result.names[class_id]
        if kind not in NAMES:
            continue
        crop = square_crop(image, box)
        if crop is not None:
            crops.append(crop)
            detections.append({'box': tuple(map(round, box)), 'signal_type': kind, 'box_score': score})

    if classifier is not None and crops:
        for detection, prediction in zip(detections, predict_yolo(classifier, crops)):
            detection.update(yolo=apply_live_gate(prediction, detection['signal_type']),
                             yolo_confidence=prediction[1])
    for detection, crop in zip(detections, crops):
        kind = detection['signal_type']
        features = lamp_features(crop, kind, layouts=LIVE_LAYOUTS)
        detection.update(opencv=classify_rule(features, thresholds[kind]), brightest=features[0],
                         brightness=float(features[1]), gap=float(features[2]), crop=crop)
    return detections


def label(image, text, origin, scale=.54, color=(240, 240, 240)):
    cv2.putText(image, text, origin, cv2.FONT_HERSHEY_SIMPLEX, scale, color, 1, cv2.LINE_AA)


def draw_frame(image, detections, distance_cm):
    height, width = image.shape[:2]
    view = cv2.copyMakeBorder(image, 30, 0, 0, 242, cv2.BORDER_CONSTANT, value=(26, 26, 26))
    distance = f' | Tape: {distance_cm:g} cm' if distance_cm is not None else ''
    label(view, f'YOLO signal boxes: {len(detections)}{distance}', (10, 20))
    for index, item in enumerate(detections, start=1):
        left, top, right, bottom = item['box']
        line = f"#{index} {NAMES[item['signal_type']]}  CV {item['opencv'].upper()}"
        color = (118, 225, 155)
        if 'yolo' in item:
            line += f" | YOLO {item['yolo'].upper()}"
            if item['yolo'] != item['opencv']:
                color = (55, 184, 255)
        cv2.rectangle(view, (left, top + 30), (right, bottom + 30), color, 2)
        (text_width, _), _ = cv2.getTextSize(line, cv2.FONT_HERSHEY_SIMPLEX, .49, 1)
        x = max(0, min(left, width - text_width - 12))
        y = max(49, top + 28)
        cv2.rectangle(view, (x, y - 18), (min(width - 1, x + text_width + 10), y + 4), (25, 25, 25), -1)
        label(view, line, (x + 5, y), .49, color)

    panel_x = width + 12
    if detections:
        index, item = max(enumerate(detections, start=1), key=lambda pair: pair[1]['box_score'])
        kind = item['signal_type']
        label(view, f"#{index} {NAMES[kind]} | box {item['box_score']:.2f}", (panel_x, 53))
        view[69:229, panel_x:panel_x + 160] = item['crop']
        if 'yolo' in item:
            label(view, f"YOLO: {item['yolo'].upper()} ({item['yolo_confidence']:.2f})", (panel_x, 256))
        label(view, f"OpenCV: {item['opencv'].upper()}", (panel_x, 282))
        label(view, f"Brightest slot: {item['brightest'].upper()}", (panel_x, 308), .48)
        label(view, f"Brightness: {item['brightness']:.0f} | Gap: {item['gap']:.0f}", (panel_x, 332), .48)
        layout = 'Ped: Red (top) / Green'
        if kind == 'vehicle_signal':
            layout = 'Car: ' + ' / '.join(state.title() for state, _, _ in LIVE_LAYOUTS[kind])
        label(view, layout, (panel_x, 365), .44)
    else:
        label(view, 'Waiting for a signal box', (panel_x, 53), .49)
    label(view, 'Q to quit', (panel_x, height + 18), .46)
    return view


def show_live(args, detector, classifier, thresholds):
    if not (os.environ.get('DISPLAY') or os.environ.get('WAYLAND_DISPLAY')):
        raise RuntimeError('Open this in the Ubuntu desktop terminal.')
    state = LiveFrames()
    print('Connecting to Pinky camera. Press Q to quit.', flush=True)
    with open_camera(args.host, 640, 480) as (camera, frames):
        reader = Thread(target=state.read_camera, args=(camera, frames), daemon=True)
        reader.start()
        previous = None
        shown = False
        try:
            while True:
                with state.changed:
                    if state.error:
                        raise RuntimeError(state.error)
                    jpeg = state.latest
                if jpeg is not None and jpeg is not previous:
                    previous = jpeg
                    image = decode(jpeg)
                    if image is not None:
                        detections = compare_frame(image, detector, classifier, thresholds)
                        cv2.imshow(WINDOW, draw_frame(image, detections, args.distance_cm))
                        shown = True
                key = cv2.waitKey(20) & 0xFF
                if key in (ord('q'), ord('Q'), 27):
                    break
                if shown and cv2.getWindowProperty(WINDOW, cv2.WND_PROP_VISIBLE) < 1:
                    break
        finally:
            state.close()
            stop_process(camera)
            reader.join(timeout=1)
            cv2.destroyAllWindows()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--host', default='pinky@192.168.4.1', help='Pinky SSH address')
    parser.add_argument('--detector-weights', type=Path, default=DETECTOR_WEIGHTS,
                        help='YOLO checkpoint for vehicle and pedestrian signal detection')
    state_mode = parser.add_mutually_exclusive_group()
    state_mode.add_argument('--opencv-only', action='store_true',
                            help='Use OpenCV for the light state (default)')
    state_mode.add_argument('--state-weights', type=Path,
                            help='Optional external YOLO state classifier for comparison')
    parser.add_argument('--distance-cm', type=float, help='Tape-measured distance displayed on screen')
    parser.add_argument('--image', type=Path, help='Compare on a saved frame instead of connecting to Pinky')
    parser.add_argument('--output', type=Path, help='Annotated image output for --image')
    args = parser.parse_args()
    if args.distance_cm is not None and (not isfinite(args.distance_cm) or args.distance_cm <= 0):
        parser.error('--distance-cm must be a positive finite value')
    if bool(args.image) != bool(args.output):
        parser.error('--image and --output must be used together')
    detector_weights = args.detector_weights.expanduser()
    if not detector_weights.is_file():
        parser.error(f'Detector weights not found: {detector_weights}')
    state_weights = args.state_weights.expanduser() if args.state_weights else None
    if state_weights is not None and not state_weights.is_file():
        parser.error(f'State classifier weights not found: {state_weights}')

    import torch
    from ultralytics import YOLO

    cv2.setNumThreads(1)
    torch.set_num_threads(min(4, torch.get_num_threads()))
    thresholds = json.loads((HERE / 'results/summary.json').read_text())['thresholds']
    detector = YOLO(str(detector_weights))
    if detector.task != 'detect' or set(detector.names.values()) != NAMES.keys():
        parser.error('Detector must have vehicle_signal and pedestrian_signal classes')
    classifier = YOLO(str(state_weights)) if state_weights is not None else None
    if args.image is None:
        show_live(args, detector, classifier, thresholds)
        return
    image = cv2.imread(str(args.image))
    if image is None:
        raise OSError(f'Cannot read frame: {args.image}')
    detections = compare_frame(image, detector, classifier, thresholds)
    if not cv2.imwrite(str(args.output), draw_frame(image, detections, args.distance_cm)):
        raise OSError(f'Cannot write annotated frame: {args.output}')
    print(json.dumps([{key: value for key, value in item.items() if key != 'crop'} for item in detections]))


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        pass
    except (ImportError, OSError, RuntimeError) as error:
        print(f'Pinky comparison: {error}', file=sys.stderr)
        raise SystemExit(1) from error
