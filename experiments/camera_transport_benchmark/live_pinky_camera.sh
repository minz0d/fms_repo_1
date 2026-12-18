#!/usr/bin/env bash
set -euo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")"

case ${1:-} in
  --udp)
    shift
    exec bash live_pinky_udp.sh "$@"
    ;;
  --ros2)
    shift
    ;;
  -h|--help)
    printf '%s\n' \
      'Usage: bash live_pinky_camera.sh [--ros2|--udp] LAPTOP_IP [--frames COUNT]' \
      '       [--robot-id ID] [--pinky-host USER@IP] [--no-preview] [--sender-only]'
    exit 0
    ;;
esac

laptop_ip=${1:?Run bash live_pinky_camera.sh --help for usage}
shift
robot_id=${AMO_ROBOT_ID:-pinky_de7b}
pinky_host=${AMO_PINKY_SSH_HOST:-pinky@192.168.4.1}
preview_port=${AMO_PREVIEW_PORT:-18080}
ros_domain=${ROS_DOMAIN_ID:-37}
show_preview=true
start_interface=true
frame_args=()
while (( $# )); do
  case $1 in
    --frames)
      count=${2:?Specify a frame count after --frames}
      if [[ ! $count =~ ^[1-9][0-9]*$ ]]; then
        printf 'Enter a positive frame count.\n' >&2
        exit 2
      fi
      frame_args=(--frames "$count")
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
    *)
      printf 'Unknown option %s. Use --udp first to run a UDP camera test.\n' "$1" >&2
      exit 2
      ;;
  esac
done

if [[ ! $laptop_ip =~ ^[0-9]{1,3}(\.[0-9]{1,3}){3}$ ||
      ! $robot_id =~ ^[A-Za-z_][A-Za-z0-9_]{0,31}$ ]]; then
  printf 'Enter a laptop IPv4 address and a valid Pinky ID.\n' >&2
  exit 2
fi

if $start_interface; then
  robot_ids=${AMO_ROBOT_IDS:-$robot_id}
  if [[ ,${robot_ids// /}, != *",$robot_id,"* ]]; then
    printf 'Add %s to AMO_ROBOT_IDS on AI Interface.\n' "$robot_id" >&2
    exit 2
  fi
  AMO_UDP_BIND=127.0.0.1 ROS_DOMAIN_ID="$ros_domain" AMO_ROBOT_IDS="$robot_ids" AMO_PINKY_IP="${AMO_PINKY_IP:-${pinky_host#*@}}" \
    docker compose up -d --build --wait
fi

if $show_preview; then
  preview_url="http://127.0.0.1:$preview_port/preview.mjpg"
  printf 'ROS 2 camera preview %s\n' "$preview_url"
  if command -v ffplay >/dev/null 2>&1; then
    ffplay -loglevel error -an -fflags nobuffer -framedrop -window_title 'Pinky Camera (ROS 2)' \
      -f mpjpeg -i "$preview_url" </dev/null &
    player=$!
    trap 'kill "$player" 2>/dev/null || true; wait "$player" 2>/dev/null || true' EXIT
  fi
fi

remote_script=$(cat <<'REMOTE'
set -eo pipefail
export ROS_STATIC_PEERS=$1 ROS_DOMAIN_ID=$2 ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp FASTDDS_BUILTIN_TRANSPORTS=UDPv4
shift 2
source /opt/ros/jazzy/setup.bash
work=$(mktemp -d /tmp/amo-ros-camera.XXXXXX)
trap 'rm -rf -- "$work"' EXIT
cd "$work"
tar -xf -
python3 -u ros_camera.py "$@"
REMOTE
)
printf -v remote_command 'bash -c %q bash %q %q' "$remote_script" "$laptop_ip" "$ros_domain"
printf -v sender_options ' %q' --robot-id "$robot_id" "${frame_args[@]}"
tar -cf - ros_camera.py stream_camera.py send_image.py protocol.py udp_latency.py |
  ssh -T -o ConnectTimeout=5 -- "$pinky_host" "$remote_command$sender_options"
