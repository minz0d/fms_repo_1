#!/usr/bin/env bash
# Pinky: send camera frames to the laptop and gate motor commands.
# Needs the Pinky bringup (camera, LiDAR, odometry) already running.
# The guard starts disarmed; arm it from any machine on the same domain:
#   ros2 topic pub --once /amode/arm std_msgs/msg/Bool "{data: true}"
#
#   scripts/pinky.sh <laptop ip> [vehicle number]
set -euo pipefail

HOST=${1:?laptop IP address}
VEHICLE=${2:-1}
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
python3 -m amode_drive.ros.camera_sender --ros-args \
  -p host:="$HOST" -p vehicle:="$VEHICLE"
