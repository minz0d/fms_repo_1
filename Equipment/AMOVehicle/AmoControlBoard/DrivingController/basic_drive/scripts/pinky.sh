#!/usr/bin/env bash
# Pinky: send camera frames to the laptop and gate motor commands.
# Needs the Pinky bringup (camera, LiDAR, odometry) already running.
# The guard starts disarmed; arm it from any machine on the same domain:
#   ros2 topic pub --once /amode/arm std_msgs/msg/Bool "{data: true}"
#
#   scripts/pinky.sh <laptop ip> [vehicle number] [AI Interface PC ip]
# With the AI PC address the same camera frames also go there (AMO2, port
# ${AMODE_VISION_PORT:-5002}) as robot pinky_<vehicle number>.
set -euo pipefail

HOST=${1:?laptop IP address}
VEHICLE=${2:-1}
VISION=${3:-}
HERE=$(cd "$(dirname "$0")/.." && pwd)
export PYTHONPATH="$HERE${PYTHONPATH:+:$PYTHONPATH}"
set +u  # ROS setup scripts read unset variables.
source /opt/ros/jazzy/setup.bash
set -u
export ROS_DOMAIN_ID=${AMODE_DOMAIN:-30}  # Team domain; the Pinky bringup must use it too.
echo "ROS_DOMAIN_ID=$ROS_DOMAIN_ID -> laptop $HOST"

python3 -m amode_drive.ros.pinky_guard &
GUARD=$!
trap 'kill $GUARD 2>/dev/null; wait' EXIT INT TERM
EXTRA=()
if [ -n "$VISION" ]; then
  EXTRA=(-p vision_host:="$VISION" -p vision_port:="${AMODE_VISION_PORT:-5002}")
  echo "camera frames also to the AI Interface PC $VISION"
fi
python3 -m amode_drive.ros.camera_sender --ros-args \
  -p host:="$HOST" -p vehicle:="$VEHICLE" "${EXTRA[@]}"
