#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
python3 -m venv .venv
.venv/bin/python -m pip install -r requirements.lock
.venv/bin/python download_models.py
.venv/bin/python -m pip check
printf '\n설치 완료. lab_connection.env.example을 복사하고 카메라 설정을 입력하세요.\n'
