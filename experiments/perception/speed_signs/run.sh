#!/usr/bin/env bash
set -euo pipefail

project_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
python="${PINKY_PYTHON:-$project_dir/.venv/bin/python}"

if ! command -v "$python" >/dev/null; then
  printf '먼저 bash "%s/setup.sh"를 실행해 주세요.\n' "$project_dir" >&2
  exit 1
fi

exec "$python" -B "$project_dir/live_speed_sign.py" "$@"
