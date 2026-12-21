#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
if [ -f lab_connection.env ]; then
    set -a
    source lab_connection.env
    set +a
fi
if [ ! -x .venv/bin/python ]; then
    printf 'Run bash setup.sh first.\n' >&2
    exit 1
fi
if [ "${1:-}" = identity ]; then
    shift
    exec .venv/bin/python face_identity_app.py "$@"
fi
if [ "${1:-}" = shape ]; then
    shift
    exec .venv/bin/python face_shape_app.py "$@"
fi
exec .venv/bin/python stereo_lab.py "$@"
