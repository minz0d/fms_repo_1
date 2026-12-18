#!/usr/bin/env bash
set -euo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")"

if [[ ${1:-} == -h || ${1:-} == --help ]]; then
  printf '%s\n' 'Usage: bash run.sh LAPTOP_IP [--frames COUNT] [--fps FPS] [--robot-id ID]' \
    '       [--pinky-host USER@IP] [--no-preview] [--sender-only] [--measure-udp] [--lane-results]'
  exit 0
fi

laptop_ip=${1:?Usage: bash run.sh LAPTOP_IP [--frames COUNT] [--fps FPS] [--robot-id ID] [--pinky-host USER@IP] [--no-preview] [--sender-only] [--measure-udp] [VISION_INTERVAL_SECONDS]}
shift
robot_id=${AMO_ROBOT_ID:-}
pinky_host=${AMO_PINKY_SSH_HOST:-pinky@192.168.4.1}
udp_port=${AMO_UDP_PORT:-5002}
preview_port=${AMO_PREVIEW_PORT:-18082}
show_preview=true
start_interface=true
lane_results=0
sender_args=()
positionals=()
while (( $# )); do
  case $1 in
    --frames)
      count=${2:?Specify a frame count after --frames}
      if [[ ! $count =~ ^[1-9][0-9]*$ ]]; then
        printf 'Enter a positive frame count.\n' >&2
        exit 2
      fi
      sender_args+=(--frames "$count")
      shift 2
      ;;
    --fps)
      fps=${2:?Specify the camera FPS after --fps}
      if [[ ! $fps =~ ^[1-9][0-9]*$ ]]; then
        printf 'Enter a positive camera FPS.\n' >&2
        exit 2
      fi
      sender_args+=(--fps "$fps")
      shift 2
      ;;
    --robot-id)
      robot_id=${2:?Specify a Pinky ID after --robot-id}
      shift 2
      ;;
    --pinky-host)
      pinky_host=${2:?Specify the SSH user and host after --pinky-host}
      shift 2
      ;;
    --sender-only)
      start_interface=false
      show_preview=false
      shift
      ;;
    --no-preview)
      show_preview=false
      shift
      ;;
    --lane-results)
      lane_results=1
      sender_args+=(--lane-results)
      shift
      ;;
    --measure-udp)
      sender_args+=(--measure-udp)
      shift
      ;;
    -*)
      printf 'Unknown option %s.\n' "$1" >&2
      exit 2
      ;;
    *)
      positionals+=("$1")
      shift
      ;;
  esac
done
vision_interval=${positionals[0]:-0}
pinky_host=${positionals[1]:-$pinky_host}

if (( ${#positionals[@]} > 2 )) ||
   [[ ! $laptop_ip =~ ^[0-9]{1,3}(\.[0-9]{1,3}){3}$ ||
      ! $vision_interval =~ ^[0-9]+(\.[0-9]+)?$ ||
      ! $udp_port =~ ^[0-9]+$ || ! $preview_port =~ ^[0-9]+$ ||
      ( -n $robot_id && ! $robot_id =~ ^[A-Za-z_][A-Za-z0-9_]{0,31}$ ) ]]; then
  printf 'Check the laptop IPv4 address, Vision interval, ports, and Pinky ID.\n' >&2
  exit 2
fi
if [[ -n $robot_id ]]; then
  sender_args+=(--robot-id "$robot_id")
fi

if $start_interface; then
  AMO_UDP_BIND="$laptop_ip" AMO_PINKY_LANE_RESULTS="$lane_results" docker compose -f ../../../docker/vision-driving.compose.yaml up -d --build --wait
fi

if $show_preview; then
  preview_url="http://127.0.0.1:$preview_port/preview.mjpg"
  printf '노트북 UDP 미리보기: %s\n' "$preview_url"
  if command -v ffplay >/dev/null 2>&1; then
    ffplay -loglevel error -an -fflags nobuffer -framedrop -window_title 'Pinky Camera (UDP)' \
      -f mpjpeg -i "$preview_url" </dev/null &
    player=$!
    trap 'kill "$player" 2>/dev/null || true; wait "$player" 2>/dev/null || true' EXIT
  fi
fi

printf -v remote_args ' %q' --host "$laptop_ip" --port "$udp_port" \
  --vision-interval "$vision_interval" "${sender_args[@]}"
tar --exclude='__pycache__' -cf - pinky common/__init__.py common/protocol.py |
  ssh -T -o ConnectTimeout=5 -- "$pinky_host" \
    "mkdir -p /tmp/amo-ai-udp && cd /tmp/amo-ai-udp && tar -xf - && exec python3 -u -m pinky.camera$remote_args"
