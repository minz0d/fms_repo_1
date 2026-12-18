#!/usr/bin/env bash
set -euo pipefail

folder="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
python3 -m venv "$folder/.venv"
"$folder/.venv/bin/python" -m pip install -r "$folder/requirements.txt"
"$folder/.venv/bin/esptool" version
