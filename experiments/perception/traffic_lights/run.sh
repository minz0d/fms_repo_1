#!/usr/bin/env bash
set -euo pipefail

project_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
python="${PINKY_PYTHON:-$project_dir/.venv/bin/python}"

if ! command -v "$python" >/dev/null; then
  printf 'Python 실행 파일을 찾을 수 없습니다. 먼저 bash "%s/setup.sh"를 실행하세요.\n' "$project_dir" >&2
  exit 1
fi

if [[ "${1:-}" == '--compare' ]]; then
  shift
  exec "$python" -B "$project_dir/live_compare.py" \
    --state-weights "$project_dir/checkpoints/selected_best.pt" "$@"
fi

exec "$python" -B "$project_dir/live_compare.py" "$@"
