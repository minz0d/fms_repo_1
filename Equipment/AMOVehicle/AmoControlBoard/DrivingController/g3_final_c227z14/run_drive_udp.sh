#!/usr/bin/env bash
# PC 2, Pinky guard disarmed. Stop the previous PC 2 process before launching.
set -euo pipefail
kit=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
team=$HOME/fms_repo_1/Equipment/AMOVehicle/AmoControlBoard/DrivingController/basic_drive
baseline=$HOME/amode_pc/turns_patch
calib=$HOME/calib/pinky_de7b.yaml
maps="$kit/maps"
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
    source "$HOME/amode_pc/pc_env.sh" || exit 1
    [[ "$ROS_DOMAIN_ID" == 30 ]] || { echo 'PC의 ROS_DOMAIN_ID=30 설정을 확인하세요.' >&2; exit 1; }
    export FASTDDS_BUILTIN_TRANSPORTS=UDPv4 PYTHONNOUSERSITE=1
    timeout 16s python3 -BPu "$kit/preflight.py"
) || { echo '시작 전 확인 실패. G3 주행기를 시작하지 않았습니다.' >&2; exit 1; }
echo 'G3 CAMERA FIRST | CLAUDE c2.27z14 (bl_in dash rules near the corner only) + c2.27z13 (merge arc from yield line) + c2.27z11 (entry done on held arc) + c2.27z10 (entry arc held, near marks) + c2.27z9 (entry guide dash circle) + c2.27z8 (bl_in dash line first) + c2.27z7 (lane 2 centred on dashes) + c2.27z6 (never waits: dash line / creep) + c2.27z5 (blind path really on) + c2.27z4 (bl_in lane 2 forced) + c2.27z3 (exit path tracking fix) + c2.27z2 (depot D1-D4 arc exit, bl_in lane 2 keep) + c2.27y (no LiDAR obstacle stop) + c2.27x (blind follow, V2L 2-3 marks) + c2.27w (retry, no vision abort) + c2.27v (V2L 3 marks) + c2.27u (route02 straight/merge = lc2.25) + c2.27l (lane change gap) + c2.27k (final straight keep) + c2.27 (left turn tail) + c2.26 (start align, arc memory 30s, dash reacquire, VLC odom done) + lc2.25 (camera turn exit, VLC retry) + lc2.24 (turn approach hold, turn guard rebase, curb-only links, wait 8 s) + lc2.23 (coast <0.7s) + lc2.22 (goal along lane) + lc2.21 (start-on-link skip, straight ref, gate log) + lc2.20 (arc memory by distance, lc2.18 waits) + lc2.19 (held line follows robot) + lc2.17 (stop line then straight on held heading) + lc2.16 (straight hold from stage start, zebra rows) + lc2.15 (map 2026-12-15) + lc2.14 (lane change ignores crossing guide arcs) + lc2.13c (round guide marks on links, guide by circle+tangent, zebra masked, no-line release) + lc2.12 (guide links, all bends, straight hold) + lc2.11c | T1 lane memory (2.0 s / 10 cm) + recent arc memory | PC 2에서 RViz 목표를 직접 받습니다.'
exec docker run --rm -it --name amode-drive --network host --ipc=host \
  -e ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-30}" -e RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
  -e FASTDDS_BUILTIN_TRANSPORTS=UDPv4 \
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
    timeout 13s python3 -BPu /opt/amode_final/g3_check_tf_udp.py --ros-args --disable-external-lib-logs
    export PYTHONPATH=/opt/amode_final:/opt/amode_patch:/opt/amode_drive:/opt/amode_maps:${PYTHONPATH:-}
    unset FASTDDS_BUILTIN_TRANSPORTS
    export FASTDDS_DEFAULT_PROFILES_FILE=/opt/amode_final/fastdds_vision.xml
    export FASTRTPS_DEFAULT_PROFILES_FILE="$FASTDDS_DEFAULT_PROFILES_FILE"
    echo "G3 VISION | camera SHM + UDP | brain UDPv4"
    exec ros2 launch /opt/amode_final/g3_vision.launch.py calibration:=/opt/amode_calib.yaml scenario:=none scan_yaw:=3.14159265'
