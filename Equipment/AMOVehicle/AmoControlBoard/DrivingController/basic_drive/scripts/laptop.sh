#!/usr/bin/env bash
# Laptop: run the vision stack, camera receiver and driving brain in the vision
# team's image. Motion still needs the Pinky guard to be armed.
#
#   scripts/laptop.sh <domain id> <calibration.yaml> [scenario] [extra launch args]
#   scripts/laptop.sh 30 ~/calib/pinky_1.yaml F1
set -euo pipefail

DOMAIN=${1:?ROS domain id of the robot (30-33)}
CALIB=$(realpath "${2:?calibration YAML for this robot}")
SCENARIO=${3:-none}
shift $(( $# < 3 ? $# : 3 ))
IMAGE=${AMODE_VISION_IMAGE:-amode-lane-v4:jazzy-cpu}
HERE=$(cd "$(dirname "$0")/.." && pwd)
MAPS=$(cd "$HERE/../../../../../maps" && pwd)

# PYTHONPATH is extended inside the container: replacing it with -e would hide
# the vision image's own modules (autodrive_vision).
# Large camera images need a bigger shared-memory segment (config/fastdds_laptop.xml).
# AMODE_DDS_TRANSPORTS=<builtin mode> skips the profile, e.g. for a comparison.
PROFILE=/opt/amode_drive/config/fastdds_laptop.xml
DDS=(-e FASTRTPS_DEFAULT_PROFILES_FILE=$PROFILE -e FASTDDS_DEFAULT_PROFILES_FILE=$PROFILE)
if [ -n "${AMODE_DDS_TRANSPORTS:-}" ]; then
  DDS=(-e FASTDDS_BUILTIN_TRANSPORTS="$AMODE_DDS_TRANSPORTS")
fi
# Only one copy may run: stop a container left over from an earlier start.
docker rm -f amode-drive >/dev/null 2>&1 || true
docker run --rm -it --name amode-drive --network host --ipc=host \
  -e ROS_DOMAIN_ID="$DOMAIN" \
  -e RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
  "${DDS[@]}" \
  -v "$HERE":/opt/amode_drive:ro \
  -v "$MAPS":/opt/amode_maps:ro \
  -v "$CALIB":/opt/amode_calib.yaml:ro \
  "$IMAGE" \
  bash -c 'export PYTHONPATH=/opt/amode_drive:/opt/amode_maps:${PYTHONPATH:-}
    exec ros2 launch /opt/amode_drive/launch/brain.launch.py \
    calibration:=/opt/amode_calib.yaml scenario:="$0" "$@"' "$SCENARIO" "$@"
