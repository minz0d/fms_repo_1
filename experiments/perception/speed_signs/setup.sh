#!/usr/bin/env bash
set -euo pipefail

project_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
model="$project_dir/models/yolov8s-best.pt"
model_url='https://raw.githubusercontent.com/HanzlaAslam/road-sign-detection-yolo/main/yolov8s-best.pt'
model_sha256='c62e044a49bc095edb3644794c7194062ebbe64d398a8141e41f29be344ae721'

if [[ "$#" -gt 1 || ( "$#" -eq 1 && ! -f "$1" ) ]]; then
  printf '%s\n' 'Usage: bash setup.sh [path/to/yolov8s-best.pt]' >&2
  exit 2
fi

if ! command -v python3.12 >/dev/null; then
  printf '%s\n' 'Python 3.12이 필요합니다. Ubuntu 24.04에서는 python3.12-venv를 설치하세요.' >&2
  exit 1
fi

verify_model() {
  local checksum
  checksum="$(sha256sum < "$1")"
  if [[ "${checksum%% *}" != "$model_sha256" ]]; then
    printf '모델 SHA-256이 테스트한 가중치와 다릅니다. 원본 yolov8s-best.pt를 확인하세요.\n' >&2
    return 1
  fi
}

if [[ -f "$model" ]]; then
  verify_model "$model"
else
  mkdir -p "$project_dir/models"
  temporary="$(mktemp "$project_dir/models/.checkpoint.XXXXXX")"
  trap 'rm -f -- "$temporary"' EXIT
  if [[ "$#" -eq 1 ]]; then
    cp -- "$1" "$temporary"
  else
    curl --fail --silent --show-error --location --retry 2 --connect-timeout 15 \
      --proto '=https' --proto-redir '=https' --output "$temporary" "$model_url"
  fi
  verify_model "$temporary"
  mv -- "$temporary" "$model"
  trap - EXIT
fi

python3.12 -m venv "$project_dir/.venv"
python="$project_dir/.venv/bin/python"
"$python" -m pip install --index-url https://download.pytorch.org/whl/cpu \
  'torch==2.11.0+cpu' 'torchvision==0.26.0+cpu'
"$python" -m pip install -r "$project_dir/requirements.txt"
"$python" -m pip check
"$python" -B -c 'import cv2, torch, torchvision, ultralytics'
printf '%s\n' '설치 완료. bash run.sh로 실행하세요.'
