#!/usr/bin/env bash
set -euo pipefail

if (( $# < 1 || $# > 2 )); then
  printf '%s\n' 'Usage: bash run_floor_teleop.sh SSH_CONTROL_SOCKET [PINKY_SSH_HOST]' >&2
  exit 2
fi
cd -- "$(dirname -- "${BASH_SOURCE[0]}")"
host=${2:-pinky@192.168.4.1}
control=(ssh -S "$1" -o BatchMode=yes -o StrictHostKeyChecking=yes)
receiver_port=${PINKY_DRIVE_RECEIVER_PORT:-8082}
reverse_port=${PINKY_REVERSE_PORT:-18085}
domain=${PINKY_ROS_DOMAIN_ID:-31}
near_height=${PINKY_NEAR_HEIGHT_PX:-}
after_loss=${PINKY_AFTER_LOSS:-0}
if [[ "$after_loss" != 0 && "$after_loss" != 1 ]] || [[ "$after_loss" == 1 && -z "$near_height" ]]; then
  echo 'Set PINKY_NEAR_HEIGHT_PX when enabling PINKY_AFTER_LOSS=1.' >&2
  exit 2
fi
if [[ -n "$near_height" && ! "$near_height" =~ ^[1-9][0-9]{0,3}$ ]]; then
  echo 'PINKY_NEAR_HEIGHT_PX must be a positive pixel height (1–9999).' >&2
  exit 2
fi
for number in "$receiver_port" "$reverse_port" "$domain"; do
  [[ $number =~ ^[0-9]{1,5}$ ]] || exit 2
done
tunnel="127.0.0.1:$reverse_port:127.0.0.1:$receiver_port"

"${control[@]}" -O check -- "$host"
remote_dir=$("${control[@]}" -T -- "$host" 'mktemp -d /tmp/pinky-floor-teleop.XXXXXX')
[[ $remote_dir =~ ^/tmp/pinky-floor-teleop\.[A-Za-z0-9]+$ ]] || exit 1
forwarded=0
cleanup() {
  if (( forwarded )); then
    "${control[@]}" -O cancel -R "$tunnel" -- "$host" >/dev/null 2>&1 || true
  fi
  "${control[@]}" -T -- "$host" "rm -rf -- '$remote_dir'" >/dev/null 2>&1 || true
}
trap cleanup EXIT
"${control[@]}" -o ExitOnForwardFailure=yes -O forward -R "$tunnel" -- "$host"
forwarded=1

work_dir=$(mktemp -d)
cat > "$work_dir/start.sh" <<'PINKY_START'
#!/usr/bin/env bash
set -eo pipefail
export ROS_DOMAIN_ID="$1"
url="http://127.0.0.1:$2/vision/drive-state"
source /opt/ros/jazzy/setup.bash
source /home/pinky/pinky_pro/install/setup.bash

python3 -B - "$url" "$3" <<'PREFLIGHT'
import sys
from time import time_ns
from red_floor_drive import MAX_AGE_NS, read_drive_state

if sys.argv[2]:
    from proximity_floor_drive import read_proximity_state as read_state
else:
    read_state = read_drive_state
_, captured, _ = read_state(sys.argv[1])
if abs(time_ns() - captured) > MAX_AGE_NS:
    raise SystemExit("The drive-state feed has no fresh camera frame.")
PREFLIGHT

for topic in /cmd_vel /pinky_teleop/cmd_vel_requested; do
  info=$(ros2 topic info "$topic" --no-daemon --spin-time 1 2>&1) || {
    if [[ "$info" == *"Unknown topic '$topic'"* ]]; then continue; fi
    printf '%s\n' "$info" >&2
    exit 1
  }
  printf 'Teleop already in use on %s.\n' "$topic" >&2
  exit 1
done

motor_pid=
gate_pid=
keys_pid=
cleanup() {
  if [[ -n "$keys_pid" ]]; then kill -HUP "$keys_pid" 2>/dev/null || true; fi
  for pid in "$keys_pid" "$gate_pid" "$motor_pid"; do
    if [[ -n "$pid" ]]; then
      kill -TERM "$pid" 2>/dev/null || true
      wait "$pid" 2>/dev/null || true
    fi
  done
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM HUP

bringup=$(ros2 pkg prefix pinky_bringup)
keyboard=$(ros2 pkg prefix teleop_twist_keyboard)
"$bringup/lib/pinky_bringup/bringup" --ros-args \
  --params-file "$bringup/share/pinky_bringup/config/pinky_params.yaml" </dev/null &
motor_pid=$!
gate_args=()
if [[ -n "$3" ]]; then gate_args+=(--near-height-px "$3"); fi
if [[ "$4" == 1 ]]; then gate_args+=(--after-loss); fi
python3 -B teleop_floor_gate.py --url "$url" --latch-straight "${gate_args[@]}" </dev/null &
gate_pid=$!

ready=0
for attempt in 1 2 3 4 5 6; do
  kill -0 "$motor_pid" "$gate_pid" 2>/dev/null || exit 1
  info=$(ros2 topic info -v /cmd_vel --no-daemon --spin-time 1 2>&1) || continue
  if [[ "$info" == *'Publisher count: 1'* && "$info" == *'Subscription count: 1'* &&
        "$info" == *'Node name: pinky_floor_teleop_gate'* && "$info" == *'Node name: pinky_bringup'* ]]; then
    ready=1
    break
  fi
done
if (( ! ready )); then
  printf '%s\n' 'The velocity limiter and motor driver did not connect.' >&2
  exit 1
fi

keyboard_speed=$(python3 -B -c 'from drive_control_demo import PINKY_SPEEDS; print(PINKY_SPEEDS[50])')
printf '%s\n' 'Tap i to keep moving forward, comma to reverse, k to stop. Hold j/l to turn.'
"$keyboard/lib/teleop_twist_keyboard/teleop_twist_keyboard" --ros-args \
  -p speed:="$keyboard_speed" -p turn:=0.45 -r cmd_vel:=/pinky_teleop/cmd_vel_requested </dev/tty &
keys_pid=$!
wait -n "$keys_pid" "$gate_pid" "$motor_pid"
PINKY_START

tar -cf - teleop_floor_gate.py proximity_floor_drive.py red_floor_drive.py drive_control_demo.py \
  -C ../../../Server/AMOAIServer/udp common/__init__.py common/drive_results.py common/protocol.py -C "$work_dir" start.sh |
  "${control[@]}" -T -- "$host" "tar -xf - -C '$remote_dir'"
rm -f -- "$work_dir/start.sh"
rmdir -- "$work_dir"
"${control[@]}" -tt -- "$host" "cd '$remote_dir' && exec bash start.sh '$domain' '$reverse_port' '$near_height' '$after_loss'"
