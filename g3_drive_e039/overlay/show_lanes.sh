#!/usr/bin/env bash
# PC display: the print view can also be opened with the robot disconnected.
set -eo pipefail
here=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
overlay=$(realpath -e -- "${1:-$here/print_board.yaml}") || {
  echo 'The registered overlay YAML does not exist.' >&2
  exit 1
}
source "$HOME/amode_pc/pc_env_d31.sh"
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4
exec ros2 launch "$here/final_lane_overlay.launch.py" "lane_yaml:=$overlay"
