#!/usr/bin/env bash
set -euo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")"
case ${1:-} in
  ai|drive|camera|logs|down) role=$1; shift ;;
  *) echo "Usage: bash run-link.sh {ai|drive|camera|logs|down} [camera options]" >&2; exit 2 ;;
esac
settings=${AMO_LINK_ENV:-.env}
if [[ ! -f $settings ]]; then
  echo 'Copy .env.example to .env and set the three IP addresses first.' >&2
  exit 2
fi
set -a
source "$settings"
set +a
export AMO_UDP_BIND=${AMO_AI_IP:?Set AMO_AI_IP}
export AMO_UDP_PORT=${AMO_UDP_PORT:-5002}
export AMO_DRIVING_HTTP_URL="http://${AMO_DRIVING_IP:?Set AMO_DRIVING_IP}:${AMO_DRIVING_PORT:-8080}/vision/results"
case $role in
  ai)
    bash setup-models.sh
    exec docker compose -f ../../../docker/vision-driving.compose.yaml up -d --build --wait ;;
  drive)
    exec python3 -Bu drive_receiver.py --bind "$AMO_DRIVING_IP" \
      --port "${AMO_DRIVING_PORT:-8080}" --source-ip "$AMO_AI_IP" ;;
  camera)
    exec bash run.sh "$AMO_AI_IP" --sender-only --pinky-host "pinky@${PINKY_IP:?Set PINKY_IP}" "$@" ;;
  logs) exec docker compose -f ../../../docker/vision-driving.compose.yaml logs -f --tail 20 "$@" ;;
  down) exec docker compose -f ../../../docker/vision-driving.compose.yaml down ;;
esac
