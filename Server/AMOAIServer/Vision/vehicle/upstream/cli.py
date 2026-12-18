"""Run the complete perception pipeline on a recorded video or local camera."""

import argparse
import json
from collections import Counter
from pathlib import Path
from time import monotonic, perf_counter, process_time

import cv2
import numpy as np

from .overlay import draw
from .pipeline import Config, FrontVehiclePipeline, Models


def model_arguments(parser: argparse.ArgumentParser) -> None:
    parser.add_argument('--vehicle-model', type=Path, required=True)
    parser.add_argument('--light-model', type=Path, required=True)
    parser.add_argument('--device', choices=['cpu', 'cuda'], default='cpu')
    parser.add_argument(
        '--config', type=Path, default=Path(__file__).with_name('config.json')
    )


def load_models(args: argparse.Namespace) -> tuple[Config, Models]:
    cv2.setNumThreads(2)
    cfg = Config.read(args.config)
    return cfg, Models(args.vehicle_model, args.light_model, cfg, args.device)


def run(args: argparse.Namespace) -> dict[str, object]:
    cfg, models = load_models(args)
    pipeline = FrontVehiclePipeline(cfg, models)
    is_live = args.source.startswith('camera:')
    capture = cv2.VideoCapture(int(args.source[7:]) if is_live else args.source)
    if not capture.isOpened():
        capture.release()
        raise ValueError('Camera or video could not be opened')
    fps = capture.get(cv2.CAP_PROP_FPS)
    if not 0 < fps <= 240:
        if not is_live:
            capture.release()
            raise ValueError('Video FPS missing')
        fps = 15.0
    start_frame = round(args.start_s * fps)
    if start_frame and (
        is_live or not capture.set(cv2.CAP_PROP_POS_FRAMES, start_frame)
    ):
        capture.release()
        raise ValueError('Cannot seek to the requested video offset')
    writer = None
    latest = None
    counts = Counter()
    timings = []
    frame_count = 0
    prior_stamp = None
    t0, cpu0 = perf_counter(), process_time()
    try:
        args.output.mkdir(parents=True, exist_ok=False)
        with (args.output / 'observations.jsonl').open('w') as journal:
            while args.limit is None or frame_count < args.limit:
                ok, image = capture.read()
                if not ok:
                    break
                frame_id = start_frame + frame_count
                stamp = (
                    monotonic()
                    if is_live
                    else capture.get(cv2.CAP_PROP_POS_MSEC) / 1000
                )
                if not is_live and (
                    prior_stamp is not None
                    and stamp <= prior_stamp
                    or stamp <= 0 < frame_id
                ):
                    stamp = frame_id / fps
                prior_stamp = stamp
                before = perf_counter()
                result = pipeline.process(image, stamp)
                elapsed_ms = (perf_counter() - before) * 1000
                rendered = draw(image, result, args.debug)
                if writer is None:
                    writer = cv2.VideoWriter(
                        str(args.output / 'front_vehicle.mp4'),
                        cv2.VideoWriter_fourcc(*'mp4v'),
                        fps,
                        (image.shape[1], image.shape[0]),
                    )
                    if not writer.isOpened():
                        raise RuntimeError('Video encoder unavailable')
                writer.write(rendered)
                if latest is None or result['intention_valid']:
                    latest = rendered
                frame_count += 1
                counts.update([result['driving_intention']])
                timings.append(elapsed_ms)
                journal.write(
                    json.dumps(
                        {
                            'source_frame': frame_id,
                            'processing_ms': elapsed_ms,
                            **result,
                        },
                        allow_nan=False,
                    )
                    + '\n'
                )
                if args.show:
                    cv2.imshow('Pinky Pro | Front Vehicle', rendered)
                    if cv2.waitKey(1) & 0xFF == ord('q'):
                        break
    finally:
        capture.release()
        if writer is not None:
            writer.release()
        if args.show:
            cv2.destroyAllWindows()
    if not frame_count:
        raise ValueError('Input produced no frames')
    wall = perf_counter() - t0
    cv2.imwrite(str(args.output / 'preview.jpg'), latest)
    report = {
        'frames': frame_count,
        'video_fps': fps,
        'frame_range': [start_frame, start_frame + frame_count - 1],
        'elapsed_s': wall,
        'pipeline_fps_with_decode_encode': frame_count / wall,
        'mean_processing_ms': float(np.mean(timings)),
        'p95_processing_ms': float(np.percentile(timings, 95)),
        'cpu_one_core_pct': (process_time() - cpu0) * 100 / wall,
        'device': args.device,
        'intention_frames': dict(counts),
        'unknown_frame_ratio': counts['UNKNOWN'] / frame_count,
        'unconfirmed_frame_ratio': (counts['UNKNOWN'] + counts['PENDING'])
        / frame_count,
    }
    (args.output / 'summary.json').write_text(json.dumps(report, indent=2) + '\n')
    return report


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    model_arguments(parser)
    parser.add_argument('--source', required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--start-s', type=float, default=0.0)
    parser.add_argument('--limit', type=int)
    parser.add_argument('--debug', action='store_true')
    parser.add_argument(
        '--show', action='store_true', help='Display labels live. Press Q to exit.'
    )
    args = parser.parse_args()
    print(json.dumps(run(args), indent=2))


if __name__ == '__main__':
    main()
