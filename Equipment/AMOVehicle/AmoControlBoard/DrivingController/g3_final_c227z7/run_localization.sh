#!/usr/bin/env bash
# PC 1. Start localization on the measured map, then the optional lane overlay.
set -eo pipefail
kit=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
source "${AMODE_PC_ENV:-$kit/deps/pc_env.sh}"
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4
map="$kit/overlay/slam_reference/map_clean.yaml"
lanes="$kit/overlay/print_board.yaml"
nav="$AMODE_PH/baseline_e086_20261208/nav2_e086_generated.yaml"
session=amode_pc
for file in "$map" "$nav"; do
    [[ -r "$file" ]] || { echo "FAIL: missing $file" >&2; exit 1; }
done

echo '== Pinky topics seen from the PC'
for topic in /scan /odom; do
    count=
    for attempt in 1 2 3 4; do
        count=$(timeout 6 ros2 topic info "$topic" 2>/dev/null | awk '/Publisher count:/{print $3}' || true)
        [[ "$count" == 1 ]] && break
        sleep 3
    done
    [[ "$count" == 1 ]] || { echo "FAIL: $topic publisher=${count:-unknown}" >&2; exit 1; }
    echo "OK: $topic"
done

if tmux has-session -t "=$session" 2>/dev/null; then
    if timeout 5 ros2 lifecycle get /amcl 2>/dev/null | grep -q '^active ' &&
       timeout 5 ros2 lifecycle get /map_server 2>/dev/null | grep -q '^active '; then
        echo 'AMCL과 map_server가 이미 활성화되어 있습니다. run_relocalize.sh를 실행하세요.'
        exit 0
    fi
    echo '기존 amode_pc 세션이 있습니다. tmux list-windows -t amode_pc 로 상태를 확인하세요.' >&2
    exit 1
fi
tmux new-session -d -s "$session" -n status 'sleep infinity'
run() {
    local window=$1
    shift
    tmux new-window -d -t "$session:" -n "$window" -e FASTDDS_BUILTIN_TRANSPORTS=UDPv4 \
        bash -c 'source "$1" && shift && exec "$@"' bash "$AMODE_PC/pc_env.sh" "$@"
    tmux set-window-option -t "$session:$window" remain-on-exit on
}
run L1 ros2 run nav2_map_server map_server --ros-args --params-file "$nav" -p "yaml_filename:=$map"
run L2 ros2 run nav2_amcl amcl --ros-args --params-file "$nav"
run L3 ros2 run nav2_lifecycle_manager lifecycle_manager --ros-args -r __node:=lifecycle_manager_localization \
    -p autostart:=true -p "node_names:=['map_server','amcl']"

active() {
    local state
    state=$(timeout 3 ros2 lifecycle get "$1" 2>/dev/null) && [[ "$state" == 'active [3]' ]]
}
deadline=$((SECONDS + 40))
until active /map_server && active /amcl; do
    if (( SECONDS >= deadline )); then
        echo 'FAIL: localization not active. Inspect tmux amode_pc windows L1, L2 and L3.' >&2
        exit 1
    fi
    sleep 1
done
echo 'OK: map_server + AMCL active'

if [[ -r "$lanes" ]]; then
    run L4 ros2 run nav2_map_server map_server --ros-args -r __node:=lane_map_server \
        -p topic_name:=lane_map -p frame_id:=map -p "yaml_filename:=$lanes"
    run L5 ros2 run nav2_lifecycle_manager lifecycle_manager --ros-args -r __node:=lifecycle_manager_lane_map \
        -p autostart:=true -p "node_names:=['lane_map_server']"
fi
echo 'NOW: RViz 2D Pose Estimate: click the robot centre and drag toward its heading.'
echo 'Waiting up to 300 s for the first /amcl_pose ...'
if timeout 300 ros2 topic echo /amcl_pose geometry_msgs/msg/PoseWithCovarianceStamped \
        --qos-durability transient_local --once --field pose.pose; then
    echo 'PC READY: AMCL pose received. Check that red scan points line up with walls in RViz.'
else
    echo 'NO POSE YET: inspect amode_pc:L2 and give 2D Pose Estimate in RViz.'
fi
