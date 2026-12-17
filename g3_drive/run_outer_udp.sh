#!/usr/bin/env bash
set -euo pipefail
kit=$(cd "$(dirname "$0")" && pwd)
exec bash "$kit/run_drive_udp.sh" "$@"
