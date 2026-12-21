#!/usr/bin/env bash
# PC 2, Pinky guard disarmed. Stop the previous PC 2 process before launching.
set -euo pipefail
kit=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
team=$HOME/fms_repo_1/Equipment/AMOVehicle/AmoControlBoard/DrivingController/basic_drive
baseline=$HOME/amode_pc/turns_patch
calib=/home/ljs/fms_z20/g3_drive_e039/runtime/calibration/pinky_e039.yaml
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
export ROS_DOMAIN_ID=31
(
    set +u
    source "$HOME/amode_pc/pc_env_d31.sh" || exit 1
    [[ "$ROS_DOMAIN_ID" == 31 ]] || { echo 'PC의 ROS_DOMAIN_ID=31 설정을 확인하세요.' >&2; exit 1; }
    export FASTDDS_BUILTIN_TRANSPORTS=UDPv4 PYTHONNOUSERSITE=1
    timeout 16s python3 -BPu "$kit/preflight.py"
) || { echo '시작 전 확인 실패. G3 주행기를 시작하지 않았습니다.' >&2; exit 1; }
echo "G3 z26_signal | V2 TL-N, TL-W, TL-E | EMPTY TRACK ONLY | green x3 required"
worker_python=${G3_SIGNAL_PYTHON:-$HOME/Documents/yolo11/bin/python}
[[ -x "$worker_python" ]] || { echo "G3_SIGNAL_PYTHON에 V2 파이썬 경로를 지정하세요." >&2; exit 1; }
lamp_dir=$(mktemp -d /dev/shm/g3-z26-light.XXXXXXXX)
lamp_pid=
stop_worker(){
    if [[ -n "$lamp_pid" ]]; then
        kill -TERM "$lamp_pid" 2>/dev/null || true
        wait "$lamp_pid" 2>/dev/null || true
    fi
    for file in request latest decision ready; do
        rm -f -- "$lamp_dir/$file" "$lamp_dir/$file.part"
    done
    rmdir "$lamp_dir" 2>/dev/null || true
}
trap stop_worker EXIT
trap 'exit 130' INT
trap 'exit 143' TERM HUP
echo "V2 신호등 모델을 불러오는 중입니다."
env -u PYTHONPATH -u PYTHONSAFEPATH G3_LAMP_DIR="$lamp_dir" OMP_NUM_THREADS=3 OPENBLAS_NUM_THREADS=1 \
    YOLO_AUTOINSTALL=false YOLO_OFFLINE=true "$worker_python" -Bsu "$kit/signal_v2/worker.py" &
lamp_pid=$!
deadline=$((SECONDS+75))
until [[ -s "$lamp_dir/ready" ]]; do
    if ! kill -0 "$lamp_pid" 2>/dev/null || ((SECONDS >= deadline)); then
        echo 'V2 초기화 실패. 위 오류를 확인하세요. 주행기를 시작하지 않았습니다.' >&2
        exit 1
    fi
    sleep .1
done
docker run --rm -it --name amode-drive --network host --ipc=host \
  -v "$lamp_dir:/run/g3_lamp:rw" -e G3_LAMP_DIR=/run/g3_lamp \
  -e ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-31}" -e RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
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
  -e G3_LIGHT_PREVIEW="${G3_LIGHT_PREVIEW:-}" -e AMODE_G3_SIGNAL=1 \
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
  -e AMODE_G3_Z18="${AMODE_G3_Z18:-1}" \
  -e AMODE_G3_Z25="${AMODE_G3_Z25:-1}" \
  -e AMODE_G3_Z20="${AMODE_G3_Z20:-1}" \
  -e AMODE_G3_Z19_WEST="${AMODE_G3_Z19_WEST:-1}" \
  -e AMODE_G3_Z19_NORTH="${AMODE_G3_Z19_NORTH:-1}" \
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
