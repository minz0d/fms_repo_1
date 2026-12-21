"""Compare the existing YOLO classifier with grayscale lamp-position rules."""

import argparse
from collections import Counter
import csv
import json
from pathlib import Path
from time import perf_counter_ns

import cv2
import numpy as np


HERE = Path(__file__).resolve().parent
DATASET = HERE / 'models/pinky_signal_state_dataset'
STATE_WEIGHTS = HERE / 'checkpoints/selected_best.pt'
LAYOUTS = {
    'vehicle_signal': (('green', .23, .50), ('yellow', .50, .50), ('red', .77, .50)),
    'pedestrian_signal': (('red', .50, .30), ('green', .50, .68)),
}
STATES = ('red', 'yellow', 'green', 'off')


def lamp_features(crop, signal_type, *, layouts=LAYOUTS):
    gray = cv2.cvtColor(crop, cv2.COLOR_BGR2GRAY)
    height, width = gray.shape
    layout = layouts[signal_type]
    scores = []
    for _, x, y in layout:
        roi = gray[round(height * (y - .11)):round(height * (y + .11)),
                   round(width * (x - .10)):round(width * (x + .10))]
        pixels = roi.ravel()
        tail = max(1, len(pixels) // 12)
        scores.append(np.partition(pixels, len(pixels) - tail)[-tail:].mean())
    order = np.argsort(scores)
    winner = order[-1]
    return layout[winner][0], scores[winner], scores[winner] - scores[order[-2]]


def classify_rule(features, thresholds):
    state, peak, margin = features
    on, gap = thresholds
    if peak <= on - 5:
        return 'off'
    if peak >= on and margin >= gap:
        return state
    return 'unknown'


def metrics(expected, predicted):
    matrix = Counter(zip(expected, predicted))
    by_state = {}
    for state in STATES:
        support = sum(n for (truth, _), n in matrix.items() if truth == state)
        positive = sum(n for (_, guess), n in matrix.items() if guess == state)
        correct = matrix[state, state]
        if support:
            by_state[state] = {'total': support, 'correct': correct, 'f1': 2 * correct / (support + positive)}
    total = len(expected)
    correct = sum(matrix[state, state] for state in STATES)
    unknown = sum(n for (_, guess), n in matrix.items() if guess == 'unknown')
    return {'total': total, 'correct': correct, 'accuracy': correct / total,
            'macro_f1': float(np.mean([r['f1'] for r in by_state.values()])), 'unknown': unknown,
            'false_green': sum(matrix[state, 'green'] for state in STATES if state != 'green'),
            'per_state': by_state, 'confusion': {a: {b: n for (t, b), n in matrix.items() if a == t}
                                                for a in STATES if a in by_state}}


def calibrate(rows, features, signal_type):
    indices = [i for i, row in enumerate(rows) if row['signal_type'] == signal_type]
    expected = np.asarray([rows[i]['state'] for i in indices])
    winners, peaks, margins = zip(*(features[i] for i in indices))
    winners, peaks, margins = np.asarray(winners), np.asarray(peaks), np.asarray(margins)
    states = tuple(s for s in STATES if s in expected)
    options = []
    for on in range(50, 241, 5):
        for gap in (5, 10, 15, 20, 25, 30, 40, 50):
            predicted = np.where(peaks <= on - 5, 'off',
                                 np.where((peaks >= on) & (margins >= gap), winners, 'unknown'))
            f1 = np.mean([2 * np.count_nonzero((expected == s) & (predicted == s))
                          / (np.count_nonzero(expected == s) + np.count_nonzero(predicted == s))
                          for s in states])
            false_green = np.count_nonzero((expected != 'green') & (predicted == 'green'))
            options.append(((f1, -false_green), on, gap))
    best = max(option[0] for option in options)
    aligned = [(on, gap) for score, on, gap in options if score == best]
    center = np.median(aligned, axis=0)
    return min(aligned, key=lambda pair: np.linalg.norm(np.asarray(pair) - center))


def read_rows(root):
    with (root / 'split_manifest.csv').open(encoding='utf-8-sig', newline='') as stream:
        return [row for row in csv.DictReader(stream) if row['status'] == 'included']


def read_image(root, row):
    path = root / row['classification_image']
    image = cv2.imread(str(path))
    if image is None or image.shape != (160, 160, 3):
        raise ValueError(f'Expected a 160x160 BGR image: {path}')
    return image


def predict_yolo(model, images):
    results = model.predict(images, imgsz=160, device='cpu', verbose=False)
    if len(results) != len(images):
        raise ValueError('YOLO prediction count mismatch')
    return [(r.names[r.probs.top1], float(r.probs.top1conf)) for r in results]


def apply_live_gate(prediction, signal_type):
    state, confidence = prediction
    if confidence < .60 or (signal_type == 'pedestrian_signal' and state == 'yellow'):
        return 'unknown'
    return state


def evaluate(model, root, rows, thresholds):
    fields = []
    for start in range(0, len(rows), 32):
        batch = rows[start:start + 32]
        images = [read_image(root, row) for row in batch]
        gray_images = [cv2.cvtColor(cv2.cvtColor(img, cv2.COLOR_BGR2GRAY), cv2.COLOR_GRAY2BGR) for img in images]
        originals = predict_yolo(model, images)
        grayscale = predict_yolo(model, gray_images)
        for row, image, gray, color_pred, gray_pred in zip(batch, images, gray_images, originals, grayscale):
            kind = row['signal_type']
            features = lamp_features(image, kind)
            rule = classify_rule(features, thresholds[kind])
            if rule != classify_rule(lamp_features(gray, kind), thresholds[kind]):
                raise ValueError('The grayscale conversion changed a brightness-only result')
            fields.append({'file': row['classification_image'], 'signal_type': kind, 'expected': row['state'],
                           'yolo': apply_live_gate(color_pred, kind), 'yolo_top1': color_pred[0],
                           'yolo_conf': round(color_pred[1], 6), 'opencv': rule,
                           'yolo_grayscale': apply_live_gate(gray_pred, kind),
                           'yolo_grayscale_conf': round(gray_pred[1], 6), 'opencv_grayscale': rule,
                           'brightest_lamp': features[0], 'brightness': round(features[1], 2),
                           'brightness_gap': round(features[2], 2)})
    return fields


def benchmark(model, root, rows, thresholds):
    samples = [(read_image(root, rows[i]), rows[i]['signal_type'])
               for i in np.linspace(0, len(rows) - 1, 200, dtype=int)]
    times = {'yolo': [], 'opencv': []}
    for i, (image, kind) in enumerate(samples[:10] + samples):
        start = perf_counter_ns()
        apply_live_gate(predict_yolo(model, [image])[0], kind)
        crossed = perf_counter_ns()
        classify_rule(lamp_features(image, kind), thresholds[kind])
        end = perf_counter_ns()
        if i >= 10:
            times['yolo'].append((crossed - start) / 1e6)
            times['opencv'].append((end - crossed) / 1e6)
    return {name: {'n': len(vals), 'median_ms': float(np.median(vals)),
                   'p95_ms': float(np.percentile(vals, 95))} for name, vals in times.items()}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--dataset', type=Path, default=DATASET)
    parser.add_argument('--state-weights', type=Path, default=STATE_WEIGHTS)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    import torch
    from ultralytics import YOLO

    cv2.setNumThreads(1)
    torch.set_num_threads(1)
    root = args.dataset / 'data/classify'
    rows = read_rows(root)
    val = [row for row in rows if row['split'] == 'val']
    test = [row for row in rows if row['split'] == 'test']
    features = [lamp_features(read_image(root, row), row['signal_type']) for row in val]
    thresholds = {kind: calibrate(val, features, kind) for kind in LAYOUTS}
    print(f'Validation {len(val)} | calibrated thresholds (brightness, separation): {thresholds}', flush=True)
    weight = args.state_weights
    model = YOLO(str(weight))
    predictions = evaluate(model, root, test, thresholds)
    args.output.mkdir(parents=True, exist_ok=False)
    with (args.output / 'predictions.csv').open('w', encoding='utf-8', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=tuple(predictions[0]))
        writer.writeheader()
        writer.writerows(predictions)
    summary = {'validation_images': len(val), 'test_images': len(test), 'thresholds': thresholds,
               'layouts': LAYOUTS, 'weight': str(weight), 'opencv_version': cv2.__version__,
               'cpu_threads': 1, 'classify_only': True, 'conditions': {}}
    for field in ('yolo', 'yolo_top1', 'opencv', 'yolo_grayscale', 'opencv_grayscale'):
        subsets = {'all': predictions, **{kind: [r for r in predictions if r['signal_type'] == kind]
                                         for kind in LAYOUTS}}
        summary['conditions'][field] = {name: metrics([r['expected'] for r in subset], [r[field] for r in subset])
                                        for name, subset in subsets.items()}
    print('Test predictions saved. Measuring single-image CPU classification time.', flush=True)
    summary['cpu_ms'] = benchmark(model, root, test, thresholds)
    (args.output / 'summary.json').write_text(json.dumps(summary, ensure_ascii=False, indent=2) + '\n')


if __name__ == '__main__':
    main()
