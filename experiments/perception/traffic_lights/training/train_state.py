#!/usr/bin/env python3
"""Train and compare Pinky traffic-light classifiers locally on one GPU."""

from collections import Counter, defaultdict
from dataclasses import asdict, dataclass
from datetime import datetime
from pathlib import Path
import csv
import gc
import hashlib
import json
import os
import shutil
import sys
import time
import traceback
from zoneinfo import ZoneInfo

from ultralytics import YOLO, settings
import torch


ROOT = Path(__file__).resolve().parents[1]
RUNS = ROOT / "runs/state"
DATA = ROOT / "models/pinky_signal_state_dataset/data/classify"
WEIGHTS = ROOT / "checkpoints/yolo11n-cls.pt"
COLORS = ("red", "yellow", "green", "off")
KOREA = ZoneInfo("Asia/Seoul")


@dataclass(frozen=True)
class Preset:
    name: str
    epochs: int
    patience: int
    brightness: float
    scale: float
    hours: float


PRESETS = (
    Preset("01_reference", 90, 24, 0.0, 0.0, 2.0),
    Preset("02_exposure", 130, 30, 0.20, 0.0, 2.5),
    Preset("03_exposure_zoom", 170, 36, 0.20, 0.08, 3.5),
)


def timestamp():
    return datetime.now(KOREA).isoformat(timespec="seconds")


def write_json(path, data):
    temporary = path.with_suffix(path.suffix + ".tmp")
    temporary.write_text(json.dumps(data, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    os.replace(temporary, path)


def progress(phase, **fields):
    write_json(RUNS / "progress.json", {"phase": phase, "time_kst": timestamp(), **fields})
    print(f"[{timestamp()}] {phase}: {fields}", flush=True)


def read_records():
    with (DATA / "split_manifest.csv").open(encoding="utf-8-sig", newline="") as stream:
        grouped = defaultdict(list)
        for row in csv.DictReader(stream):
            if row["status"] == "included":
                grouped[row["split"]].append(row)
    for split in ("train", "val", "test"):
        counts = Counter(row["state"] for row in grouped[split])
        if set(counts) != set(COLORS) or any(not (DATA / row["classification_image"]).is_file() for row in grouped[split]):
            raise RuntimeError(f"Bad data or incomplete manifest in {split}")
        print(f"{split}: {sum(counts.values()):,} images, {dict(counts)}")
    return grouped


def epoch_report(preset, began):
    def callback(trainer):
        if getattr(trainer, "epoch", None) is None:
            return
        elapsed = time.monotonic() - began
        if elapsed >= preset.hours * 3600:
            trainer.stop = True
        progress(
            "training", run_name=preset.name, epoch=trainer.epoch + 1, max_epochs=preset.epochs,
            seconds_this_launch=round(elapsed), val_top1=float(trainer.metrics.get("metrics/accuracy_top1", 0.0)),
            best_checkpoint_present=Path(trainer.best).is_file(),
        )
    return callback


def train(preset):
    record_path = RUNS / f"{preset.name}_trained.json"
    if record_path.exists():
        record = json.loads(record_path.read_text(encoding="utf-8"))
        if (RUNS / record["best"]).is_file():
            return record
        raise FileNotFoundError(RUNS / record["best"])
    began = time.monotonic()
    for batch in (16, 8):
        name = preset.name if batch == 16 else f"{preset.name}_batch8"
        last = RUNS / name / "weights/last.pt"
        progress("starting_train", run_name=name, options=asdict(preset), batch=batch,
                 resume=last.is_file())
        model = YOLO(str(last if last.is_file() else WEIGHTS))
        model.add_callback("on_fit_epoch_end", epoch_report(preset, began))
        try:
            if last.is_file():
                model.train(resume=True, device=0)
            else:
                model.train(
                    data=str(DATA), project=str(RUNS), name=name, exist_ok=True,
                    device=0, imgsz=160, epochs=preset.epochs, patience=preset.patience,
                    batch=batch, workers=4, seed=42,
                    hsv_h=0.0, hsv_s=0.0, hsv_v=preset.brightness, scale=preset.scale,
                    auto_augment=None, fliplr=0.0, flipud=0.0, erasing=0.0,
                    amp=True, save=True, save_period=15, val=True, plots=True,
                )
        except RuntimeError as error:
            if batch != 16 or "out of memory" not in str(error).lower():
                raise
            progress("retry_gpu_memory", run_name=name, next_batch=8)
            del model
            gc.collect()
            torch.cuda.empty_cache()
            continue
        trainer = model.trainer
        checkpoint = Path(trainer.best)
        if not checkpoint.is_file():
            raise FileNotFoundError(checkpoint)
        record = {
            "name": name,
            "preset": asdict(preset),
            "best": checkpoint.relative_to(RUNS).as_posix(),
            "epochs_completed": trainer.epoch + 1,
            "effective_batch": trainer.batch_size,
            "elapsed_hours": round((time.monotonic() - began) / 3600, 3),
        }
        write_json(record_path, record)
        del trainer, model
        gc.collect()
        torch.cuda.empty_cache()
        return record
    raise RuntimeError(f"Could not train {preset.name}")


def summarize(matrix):
    total = sum(matrix.values())
    per_color = {}
    for color in COLORS:
        correct = matrix[color, color]
        actual = sum(matrix[color, other] for other in COLORS)
        predicted = sum(matrix[other, color] for other in COLORS)
        per_color[color] = {
            "count": actual,
            "recall": correct / actual if actual else None,
            "precision": correct / predicted if predicted else 0.0,
            "f1": 2 * correct / (actual + predicted) if actual + predicted else None,
        }
    f1 = [values["f1"] for values in per_color.values() if values["count"]]
    return {
        "images": total, "top1": sum(matrix[c, c] for c in COLORS) / total,
        "macro_f1": sum(f1) / len(f1),
        "red_or_off_as_green": matrix["red", "green"] + matrix["off", "green"],
        "per_color": per_color,
        "confusion": {actual: {pred: matrix[actual, pred] for pred in COLORS} for actual in COLORS},
    }


def evaluate(checkpoint, records, name, split):
    progress("evaluating", run_name=name, split=split, images=len(records))
    model = YOLO(str(checkpoint))
    matrices = defaultdict(Counter)
    fields = ("file", "signal_type", "expected", "predicted", "confidence")
    destination = RUNS / f"{name}_{split}_predictions.csv"
    with destination.open("w", encoding="utf-8-sig", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(fields)
        for start in range(0, len(records), 32):
            batch = records[start:start+32]
            results = model.predict(
                [str(DATA / row["classification_image"]) for row in batch],
                imgsz=160, device=0, verbose=False,
            )
            if len(results) != len(batch):
                raise RuntimeError("Prediction batch size mismatch")
            for row, result in zip(batch, results):
                if Path(result.path).name != Path(row["classification_image"]).name:
                    raise RuntimeError("Prediction order did not match the manifest")
                predicted = result.names[result.probs.top1]
                actual = row["state"]
                kind = row["signal_type"]
                matrices["overall"][actual, predicted] += 1
                matrices[kind][actual, predicted] += 1
                writer.writerow((row["classification_image"], kind, actual, predicted,
                                 f"{float(result.probs.top1conf):.6f}"))
    metrics = {kind: summarize(matrix) for kind, matrix in matrices.items()}
    write_json(RUNS / f"{name}_{split}_metrics.json", metrics)
    del model
    gc.collect()
    torch.cuda.empty_cache()
    return metrics


def write_summary(trials, selected, test):
    lines = [
        "# Pinky 신호등 점등 상태 분류 학습",
        "",
        "세 실험 모두 같은 YOLO11n-cls 사전학습 가중치와 같은 train·val 분할로 시작했습니다.",
        "검증 세트의 클래스별 F1 평균으로 모델을 선택했습니다. 동률은 빨강·소등의 초록 오분류가 적은 순으로 판정했습니다.",
        "",
        "| 설정 | 실제/최대 에폭 | 밝기·대비 | 최대 크롭 면적 변화 | 검증 Top-1 | 검증 Macro F1 |",
        "| --- | ---: | ---: | ---: | ---: | ---: |",
    ]
    for item in trials:
        p, val = item["preset"], item["validation"]["overall"]
        lines.append(f"| {item['name']} | {item['epochs_completed']}/{p['epochs']} | {p['brightness']:.2f} | {p['scale']:.2f} | {val['top1']:.2%} | {val['macro_f1']:.2%} |")
    result = test["overall"]
    lines += ["", f"선택 모델은 **{selected['name']}**입니다. 가중치는 `selected_best.pt`입니다.",
              f"시험 {result['images']:,}장 기준 Top-1 {result['top1']:.2%}, Macro F1 {result['macro_f1']:.2%}였습니다.",
              f"시험에서 빨강·소등을 초록으로 분류한 사례는 {result['red_or_off_as_green']}건입니다.",
              "", "| 상태 | 시험 장수 | 재현율 | F1 |", "| --- | ---: | ---: | ---: |"]
    for color, score in result["per_color"].items():
        lines.append(f"| {color} | {score['count']:,} | {score['recall']:.2%} | {score['f1']:.2%} |")
    lines += ["", "시험 수치는 같은 모형을 사용한 이번 촬영의 별도 시간 구간에서 얻었습니다.",
              "실제 전체 프레임에서 신호등 박스를 찾는 단계의 성능은 포함되지 않았습니다.", ""]
    (RUNS / "summary.md").write_text("\n".join(lines), encoding="utf-8")


def main():
    if not torch.cuda.is_available():
        raise RuntimeError("GPU training requires an available CUDA device")
    settings.update({key: False for key in ("sync", "clearml", "comet", "dvc", "mlflow", "raytune", "tensorboard", "wandb")})
    torch.set_num_threads(2)
    records = read_records()
    progress("started", gpu=torch.cuda.get_device_name(0), dataset={key: len(value) for key,value in records.items()},
             base_weights_sha256=hashlib.sha256(WEIGHTS.read_bytes()).hexdigest())
    trials = []
    for preset in PRESETS:
        item = train(preset)
        metrics_path = RUNS / f"{item['name']}_val_metrics.json"
        item["validation"] = (json.loads(metrics_path.read_text(encoding="utf-8"))
                              if metrics_path.is_file() else
                              evaluate(RUNS / item["best"], records["val"], item["name"], "val"))
        trials.append(item)
        write_json(RUNS / "validation_comparison.json", trials)
    selected = max(trials, key=lambda item: (
        item["validation"]["overall"]["macro_f1"],
        -item["validation"]["overall"]["red_or_off_as_green"],
        item["validation"]["overall"]["top1"],
    ))
    best = RUNS / "selected_best.pt"
    shutil.copy2(RUNS / selected["best"], best)
    test_metrics = evaluate(best, records["test"], "selected", "test")
    write_summary(trials, selected, test_metrics)
    progress("complete", chosen_run=selected["name"], best=best.name,
             test_top1=test_metrics["overall"]["top1"], test_macro_f1=test_metrics["overall"]["macro_f1"])


if __name__ == "__main__":
    RUNS.mkdir(parents=True, exist_ok=True)
    try:
        main()
    except Exception as error:
        progress("failed", error=str(error))
        traceback.print_exc()
        sys.exit(1)

