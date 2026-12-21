"""Detect 30 and 50 km/h speed-limit signs on the Pinky camera stream."""

import argparse
import os
from pathlib import Path
import sys
from threading import Thread
from time import monotonic

import cv2

from pinky_camera import LiveFrames, decode, open_camera, stop_process


SPEED_LABELS = {'Speed Limit 30', 'Speed Limit 50'}
WINDOW = 'Pinky speed limits | 30 / 50 | Q: quit'
MODEL = Path(__file__).resolve().parent / 'models/yolov8s-best.pt'


def predict_frame(model, image, speed_classes, image_size):
    result, = model.predict(
        image, classes=speed_classes, conf=.85, imgsz=image_size,
        device='cpu', verbose=False,
    )
    if result.boxes.cls.unique().numel() > 1:
        result = result[result.boxes.conf.argmax().item()]
    return result


def describe(result):
    detections = [
        f'{result.names[int(class_id)]} {score:.2f}'
        for class_id, score in zip(result.boxes.cls.tolist(), result.boxes.conf.tolist())
    ]
    return ', '.join(detections) or 'none'


def show_live(args, model, speed_classes):
    state = LiveFrames()
    snapshot = args.snapshot
    last_snapshot = float('-inf')
    print(f'Connecting to {args.host}. Enter the SSH password here if prompted.', flush=True)
    try:
        with open_camera(args.host, args.width, args.height) as (camera, frames):
            reader = Thread(target=state.read_camera, args=(camera, frames), daemon=True)
            reader.start()
            previous = None
            shown = False
            frame_number = 0
            try:
                while True:
                    with state.changed:
                        state.changed.wait_for(
                            lambda: state.error or state.latest is not previous, timeout=.02
                        )
                        if state.error:
                            raise RuntimeError(state.error)
                        jpeg = state.latest

                    if jpeg is not None and jpeg is not previous:
                        previous = jpeg
                        image = decode(jpeg)
                        if image is not None:
                            result = predict_frame(model, image, speed_classes, args.imgsz)
                            if args.log_detections:
                                frame_number += 1
                                print(f'Frame {frame_number}: {describe(result)}', flush=True)
                            annotated = result.plot()
                            if snapshot is not None and (now := monotonic()) - last_snapshot >= 1:
                                temporary = snapshot.with_suffix('.tmp.jpg')
                                if not cv2.imwrite(str(temporary), annotated):
                                    raise OSError(f'Cannot write snapshot: {snapshot}')
                                temporary.replace(snapshot)
                                last_snapshot = now
                            cv2.imshow(WINDOW, annotated)
                            shown = True

                    if shown:
                        key = cv2.waitKey(1) & 0xFF
                        if key in (ord('q'), ord('Q'), 27):
                            break
                        try:
                            visible = cv2.getWindowProperty(WINDOW, cv2.WND_PROP_VISIBLE)
                        except cv2.error:
                            break
                        if visible < 1:
                            break
            finally:
                state.close()
                stop_process(camera)
                reader.join(timeout=1)
    finally:
        cv2.destroyAllWindows()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--host', default='pinky@192.168.4.1', help='Pinky SSH address')
    parser.add_argument('--model', type=Path, default=MODEL, help='Existing YOLO checkpoint')
    parser.add_argument('--imgsz', type=int, default=1280, help='YOLO inference size')
    parser.add_argument('--width', type=int, default=1280, help='Camera width in pixels')
    parser.add_argument('--height', type=int, default=960, help='Camera height in pixels')
    parser.add_argument('--log-detections', action='store_true', help='Print 30/50 predictions for each processed frame')
    parser.add_argument('--snapshot', type=Path, help='Update a JPEG showing the latest detections')
    parser.add_argument('--image', type=Path, help='Test one saved frame without a camera')
    parser.add_argument('--output', type=Path, help='Save the annotated image for --image')
    args = parser.parse_args()
    if min(args.imgsz, args.width, args.height) <= 0:
        parser.error('Image and camera sizes must be positive')
    if args.snapshot is not None and args.snapshot.suffix.lower() not in {'.jpg', '.jpeg'}:
        parser.error('--snapshot must use a .jpg or .jpeg filename')
    if bool(args.image) != bool(args.output):
        parser.error('--image and --output must be used together')
    if args.image is not None and args.snapshot is not None:
        parser.error('--snapshot is available in live mode only')
    model_path = args.model.expanduser()
    if not model_path.is_file():
        parser.error(f'Model not found: {model_path}. Run bash setup.sh first.')
    if args.image is None and not (os.environ.get('DISPLAY') or os.environ.get('WAYLAND_DISPLAY')):
        parser.error('Run this in the Ubuntu desktop terminal to open the camera window')

    import torch
    from ultralytics import YOLO

    cv2.setNumThreads(1)
    torch.set_num_threads(min(4, torch.get_num_threads()))
    model = YOLO(str(model_path))
    speed_classes = [index for index, name in model.names.items() if name in SPEED_LABELS]
    if model.task != 'detect' or {model.names[index] for index in speed_classes} != SPEED_LABELS:
        parser.error('The detector must include Speed Limit 30 and Speed Limit 50')
    if args.image is None:
        show_live(args, model, speed_classes)
        return

    image = cv2.imread(str(args.image))
    if image is None:
        raise OSError(f'Cannot read frame: {args.image}')
    result = predict_frame(model, image, speed_classes, args.imgsz)
    if not cv2.imwrite(str(args.output), result.plot()):
        raise OSError(f'Cannot write annotated image: {args.output}')
    print(f'{args.image.name}: {describe(result)}')


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        pass
    except (ImportError, OSError, RuntimeError) as error:
        print(f'Pinky speed test: {error}', file=sys.stderr)
        raise SystemExit(1) from error
