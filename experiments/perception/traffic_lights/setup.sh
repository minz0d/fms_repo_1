#!/usr/bin/env bash
set -euo pipefail

project_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"

if ! command -v python3.12 >/dev/null; then
  printf '%s\n' 'Python 3.12이 필요합니다. Ubuntu 24.04에서는 python3.12와 python3.12-venv를 설치하세요.' >&2
  exit 1
fi

python3.12 -m venv "$project_dir/.venv"
python="$project_dir/.venv/bin/python"

"$python" -m pip install --index-url https://download.pytorch.org/whl/cpu \
  'torch==2.11.0+cpu' 'torchvision==0.26.0+cpu'
"$python" -m pip install -r "$project_dir/requirements.txt"
"$python" -m pip check
"$python" -B -c 'import cv2, torch, torchvision, ultralytics'

printf '%s\n' '설치 완료. 폴더에서 bash run.sh로 실행하세요.'
