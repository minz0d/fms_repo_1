#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
exec bash lab.sh shape --sensitivity responsive --turn-mode either "$@"
