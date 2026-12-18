#!/usr/bin/env bash
set -euo pipefail

root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
if [[ "$#" -lt 1 || "$#" -gt 2 || ! -f "$1" ]]; then
  printf 'Usage: bash training/train_v2.sh /path/to/data.yaml [/path/to/v1-best.pt]\n' >&2
  exit 2
fi
data_yaml="$(realpath -- "$1")"
run_dir="${PINKY_RUNS_DIR:-$root/runs/detector-v2}"
weights="${2:-$root/checkpoints/v1-detector.pt}"
if [[ ! -f "$weights" ]]; then
  printf 'V1 weights not found: %s\n' "$weights" >&2
  exit 1
fi
weights="$(realpath -- "$weights")"
device="${PINKY_DEVICE:-auto}"
if [[ "$device" == "auto" ]]; then
  device="$(python -c 'import torch; print("0" if torch.cuda.is_available() else "cpu")')"
fi

amp=True
if [[ "$device" == "cpu" ]]; then
  amp=False
  printf '%s\n' 'CUDA is unavailable or CPU was selected. This run can take much longer.' >&2
fi
printf 'Device: %s | Starting weights: %s\n' "$device" "$weights"

exec yolo detect train \
  "model=$weights" "data=$data_yaml" "project=$run_dir" name=training exist_ok=False \
  "device=$device" "amp=$amp" "batch=${PINKY_BATCH:-4}" workers=2 imgsz=640 cache=False \
  "epochs=${PINKY_EPOCHS:-240}" "patience=${PINKY_PATIENCE:-55}" save=True save_period=10 \
  optimizer=AdamW lr0=0.001 lrf=0.05 cos_lr=True warmup_epochs=3 resume=False \
  degrees=8 translate=0.10 scale=0.40 shear=2.0 perspective=0.0004 \
  hsv_h=0.015 hsv_s=0.45 hsv_v=0.40 fliplr=0.50 flipud=0.0 \
  mosaic=0.70 mixup=0.05 close_mosaic=25 seed=0
