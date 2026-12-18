#!/usr/bin/env bash
set -euo pipefail

root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
if [[ "$#" -lt 1 || "$#" -gt 2 || ! -f "$1" ]]; then
  printf 'Usage: bash training/train_v1.sh /path/to/data.yaml [/path/to/yolo11n.pt]\n' >&2
  exit 2
fi
data_yaml="$(realpath -- "$1")"
weights="${2:-yolo11n.pt}"
run_dir="${PINKY_RUNS_DIR:-$root/runs/detector-v1}"

exec yolo detect train \
  "model=$weights" "data=$data_yaml" "project=$run_dir" name=training exist_ok=False \
  "device=${PINKY_DEVICE:-0}" imgsz=640 batch=4 workers=2 \
  epochs=120 patience=25 save=True save_period=-1 \
  degrees=7 translate=0.10 scale=0.40 \
  hsv_h=0.01 hsv_s=0.35 hsv_v=0.25 \
  fliplr=0.5 flipud=0.0 mosaic=0.5 close_mosaic=10
