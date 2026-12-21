#!/usr/bin/env bash
# As run_drive_udp.sh, with the Main Control link (fms_link.py) on: the vehicle
# agent starts, holds and resumes the run. AMODE_DOMAIN picks the robot (30).
# AMODE_FMS_LOCALIZE=amcl (default) takes each start from the LiDAR fix;
# fms takes it from Main Control and needs no localisation running.
# Team code, turn patch and calibrations default to this kit's runtime/ folder.
set -euo pipefail
kit=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
team=${AMODE_TEAM:-$kit/runtime/basic_drive}  # Copy matching team.sha256
export AMODE_TEAM=$team
baseline=${AMODE_TURNS:-$kit/runtime/turns_patch}
export AMODE_TURNS=$baseline
calib=${AMODE_CALIB:-$kit/runtime/calibration/pinky_de7b.yaml}
maps="$kit/maps"
bash "$kit/check.sh"
[[ -r "$calib" ]] || { echo "카메라 보정 파일을 확인하세요. $calib" >&2; exit 1; }
name=amode-drive-${AMODE_DOMAIN:-30}
if ! running=$(docker container ls -a --filter "name=^/$name$" --format '{{.Names}} {{.Status}}'); then
    echo 'Docker 실행 상태와 접근 권한을 확인하세요.' >&2
    exit 1
fi
if [[ -n "$running" ]]; then
    echo "$running" >&2
    echo '기존 amode-drive가 있습니다. 가드 해제 후 기존 PC 2 주행기를 종료하고 다시 실행하세요.' >&2
    exit 1
fi
export ROS_DOMAIN_ID=${AMODE_DOMAIN:-30}
localize=${AMODE_FMS_LOCALIZE:-amcl}
if [[ "$localize" == amcl ]]; then (
    set +u
    source "${AMODE_PC_ENV:-$HOME/amode_pc/pc_env_d31.sh}" || exit 1
    export ROS_DOMAIN_ID=${AMODE_DOMAIN:-30}
    export FASTDDS_BUILTIN_TRANSPORTS=UDPv4 PYTHONNOUSERSITE=1
    timeout 16s python3 -BPu "$kit/preflight.py"
) || { echo '시작 전 확인 실패. G3 주행기를 시작하지 않았습니다.' >&2; exit 1; }
fi
echo "G3 c2.27z17_codex + FMS link | domain $ROS_DOMAIN_ID | start pose from $localize | empty track only | AMODE_G3_NOLIDAR=${AMODE_G3_NOLIDAR:-1} | z15=${AMODE_G3_Z15:-1} | z16=${AMODE_G3_Z16:-1}"
exec docker run --rm -it --name "$name" --network host --ipc=host \
  -e ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-31}" -e RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
  -e FASTDDS_BUILTIN_TRANSPORTS=UDPv4 \
  -e AMODE_FMS=1 -e AMODE_FMS_LOCALIZE="$localize" \
  -e AMODE_FMS_GAPS="${AMODE_FMS_GAPS:-none}" -e AMODE_FMS_BAY="${AMODE_FMS_BAY:-}" \
  -e AMODE_FMS_ANCHOR_SHIFT_M="${AMODE_FMS_ANCHOR_SHIFT_M:-0}" \
  -e AMODE_G3_VMAX="${AMODE_G3_VMAX:-.075}" -e AMODE_G3_CRUISE="${AMODE_G3_CRUISE:-.060}" -e AMODE_G3_MEMORY="${AMODE_G3_MEMORY:-.026}" \
  -e AMODE_G3_VMAX="${AMODE_G3_VMAX:-.075}" -e AMODE_G3_CRUISE="${AMODE_G3_CRUISE:-.060}" -e AMODE_G3_MEMORY="${AMODE_G3_MEMORY:-.026}" \
  -e AMODE_JUNCTION='exit_m=1.5' \
  -e AMODE_STOP_AFTER_TURN=1 -e AMODE_LIVE_TURNS=1 \
  -e AMODE_LANE_CHANGE=1 -e AMODE_LC_ALLOW_NO_GOAL=0 \
  -e AMODE_GUIDE_DEBUG_TOPIC="${AMODE_GUIDE_DEBUG_TOPIC:-/pinky_1/amode/guide_debug}" \
  -e AMODE_R6_TURN_SPEED="${AMODE_R6_TURN_SPEED:-0.07}" \
  -e AMODE_R6_PREDICT_SHARE="${AMODE_R6_PREDICT_SHARE:-0.85}" \
  -e PYTHONDONTWRITEBYTECODE=1 \
  -v "$team:/opt/amode_drive:ro" -v "$maps:/opt/amode_maps:ro" \
  -v "$baseline:/opt/amode_patch:ro" -v "$kit:/opt/amode_final:ro" \
  -v "$kit/stopline_node.py:/opt/amode_drive/amode_drive/ros/stopline_node.py:ro" \
  -v "$kit/camera_receiver.py:/opt/amode_drive/amode_drive/ros/camera_receiver.py:ro" \
  -e AMODE_ZEBRA_MASK="${AMODE_ZEBRA_MASK:-1}" \
  -e AMODE_G3_SIGNAL="${AMODE_G3_SIGNAL:-1}" \
  -e AMODE_G3_COAST="${AMODE_G3_COAST:-1}" \
  -e AMODE_G3_TURN_HOLD="${AMODE_G3_TURN_HOLD:-1}" \
  -e AMODE_G3_TURN_EXIT="${AMODE_G3_TURN_EXIT:-1}" \
  -e AMODE_G3_ALIGN="${AMODE_G3_ALIGN:-1}" \
  -e AMODE_G3_LEFT_TAIL="${AMODE_G3_LEFT_TAIL:-1}" \
  -e AMODE_G3_STRAIGHT_KEEP="${AMODE_G3_STRAIGHT_KEEP:-1}" \
  -e AMODE_G3_LC_GAP="${AMODE_G3_LC_GAP:-1}" \
  -e AMODE_G3_ROUTE02="${AMODE_G3_ROUTE02:-1}" \
  -e AMODE_G3_LEFT3="${AMODE_G3_LEFT3:-1}" \
  -e AMODE_G3_RETRY="${AMODE_G3_RETRY:-1}" \
  -e AMODE_G3_BLINDPATH="${AMODE_G3_BLINDPATH:-1}" \
  -e AMODE_G3_NOSTOP="${AMODE_G3_NOSTOP:-1}" \
  -e AMODE_G3_DASHFIRST="${AMODE_G3_DASHFIRST:-1}" \
  -e AMODE_G3_GUIDEFIT="${AMODE_G3_GUIDEFIT:-1}" \
  -e AMODE_G3_Z15="${AMODE_G3_Z15:-1}" \
  -e AMODE_G3_Z16="${AMODE_G3_Z16:-1}" \
  -e AMODE_G3_NOLIDAR="${AMODE_G3_NOLIDAR:-1}" \
  -e AMODE_G3_PARK="${AMODE_G3_PARK:-1}" \
  -e AMODE_G3_BEND_SIDE="${AMODE_G3_BEND_SIDE:-1}" \
  -e AMODE_G3_VLC_ODOM_DONE="${AMODE_G3_VLC_ODOM_DONE:-1}" \
  -e AMODE_G3_VLC_RETRY="${AMODE_G3_VLC_RETRY:-1}" \
  -e AMODE_G3_TURN_REBASE="${AMODE_G3_TURN_REBASE:-1}" \
  -e AMODE_G3_CURB_ONLY="${AMODE_G3_CURB_ONLY:-1}" \
  -e AMODE_G3_WAIT_S="${AMODE_G3_WAIT_S:-8.0}" \
  -e AMODE_G3_TURN_APPROACH="${AMODE_G3_TURN_APPROACH:-0.90}" \
  -e AMODE_G3_BLIND="${AMODE_G3_BLIND:-0.25}" \
  -v "$kit/g3_lk.py:/opt/amode_drive/amode_drive/lanekeep.py:ro" -v "$kit/brain_node.py:/opt/amode_drive/amode_drive/ros/brain_node.py:ro" \
  -v "$kit/camera_frames.py:/opt/amode_drive/amode_drive/frames.py:ro" \
  -v "$calib:/opt/amode_calib.yaml:ro" "${AMODE_VISION_IMAGE:-amode-lane-v4:jazzy-cpu}" \
  bash -ec 'unset FASTDDS_DEFAULT_PROFILES_FILE FASTRTPS_DEFAULT_PROFILES_FILE
    export FASTDDS_BUILTIN_TRANSPORTS=UDPv4
    if [ "$AMODE_FMS_LOCALIZE" = amcl ]; then timeout 13s python3 -BPu /opt/amode_final/g3_check_tf_udp.py --ros-args --disable-external-lib-logs; fi
    export PYTHONPATH=/opt/amode_final:/opt/amode_patch:/opt/amode_drive:/opt/amode_maps:${PYTHONPATH:-}
    unset FASTDDS_BUILTIN_TRANSPORTS
    export FASTDDS_DEFAULT_PROFILES_FILE=/opt/amode_final/fastdds_vision.xml
    export FASTRTPS_DEFAULT_PROFILES_FILE="$FASTDDS_DEFAULT_PROFILES_FILE"
    echo "G3 VISION | camera SHM + UDP | brain UDPv4"
    exec ros2 launch /opt/amode_final/g3_vision.launch.py calibration:=/opt/amode_calib.yaml scenario:=none scan_yaw:=3.14159265'
