#!/usr/bin/env bash
# PC 2, Pinky guard disarmed. Stop the previous PC 2 process before launching.
set -euo pipefail
kit=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
team="$kit/runtime/basic_drive"
baseline="$kit/runtime/turns_patch"
calib="${AMODE_CALIB:?Set AMODE_CALIB to the absolute path of the camera calibration YAML}"
[[ "$calib" = /* && -f "$calib" ]] || { echo "Invalid camera calibration file" >&2; exit 1; }
maps="$kit/maps"
profile=/opt/amode_drive/config/fastdds_laptop.xml
bash "$kit/check.sh"
[[ -r "$calib" ]] || { echo "카메라 보정 파일을 확인하세요. $calib" >&2; exit 1; }
if ! running=$(docker container ls -a --filter 'name=^/amode-drive$' --format '{{.Names}} {{.Status}}'); then
    echo 'Docker 실행 상태와 접근 권한을 확인하세요.' >&2
    exit 1
fi
if [[ -n "$running" ]]; then
    echo "$running" >&2
    echo '기존 amode-drive가 있습니다. 가드 해제 후 기존 PC 2 주행기를 종료하고 다시 실행하세요.' >&2
    exit 1
fi
export ROS_DOMAIN_ID=30
(
    set +u
    source "$kit/runtime/pc_env.sh" || exit 1
    [[ "$ROS_DOMAIN_ID" == 30 ]] || { echo 'PC의 ROS_DOMAIN_ID=30 설정을 확인하세요.' >&2; exit 1; }
    export FASTDDS_BUILTIN_TRANSPORTS=UDPv4 PYTHONNOUSERSITE=1
    timeout 16s python3 -BPu "$kit/preflight.py"
) || { echo '시작 전 확인 실패. G3 주행기를 시작하지 않았습니다.' >&2; exit 1; }
echo 'G3 CAMERA FIRST 통합 주행기 시작. PC 2에서 RViz 목표를 직접 받습니다.'
exec docker run --rm -it --name amode-drive --network host --ipc=host \
  -e ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-30}" -e RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
  -e FASTRTPS_DEFAULT_PROFILES_FILE="$profile" -e FASTDDS_DEFAULT_PROFILES_FILE="$profile" \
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
  -v "$kit/brain_node.py:/opt/amode_drive/amode_drive/ros/brain_node.py:ro" \
  -v "$kit/camera_frames.py:/opt/amode_drive/amode_drive/frames.py:ro" \
  -v "$calib:/opt/amode_calib.yaml:ro" "${AMODE_VISION_IMAGE:-amode-lane-v4:jazzy-cpu}" \
  bash -c 'export PYTHONPATH=/opt/amode_final:/opt/amode_patch:/opt/amode_drive:/opt/amode_maps:${PYTHONPATH:-}
    exec ros2 launch /opt/amode_final/g3_vision.launch.py calibration:=/opt/amode_calib.yaml scenario:=none scan_yaw:=3.14159265'
