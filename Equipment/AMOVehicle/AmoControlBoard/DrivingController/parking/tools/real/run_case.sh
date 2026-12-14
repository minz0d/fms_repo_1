#!/usr/bin/env bash
# tools/real/run_case.sh - 실물 주차 한 회차: 녹화 + 실행 + 출발 + 결과 표를 한 번에 (학습 데이터 수집)
#
# 역할: 1. 출발 위치 (옆, 뒤 mm) 를 물음 (Enter = 비움, 참고값)
#       2. bag 녹화 시작 (영상·라이다·odom·cmd_vel·tf + 탐색 판단 근거 slot_search/debug + 주차 상태·경로)
#       3. slot_parallel_real launch (인자는 그대로 넘김, 로그는 화면 + 파일)
#       4. 두 노드 준비 + 녹화 시작이 보이면 START_WAIT 초 세고 /slot_search/start (출발)
#       5. 주차 DONE / FAIL, 탐색 FAIL, 시간 제한, Ctrl+C 중 하나면 2 초 더 녹화하고 멈춤 + 정지 명령 (cmd_vel 0)
#       6. 로그에서 결과·시간·기어·odom 오차를 뽑고, 손 측정 6 개를 물어 결과 표에 한 줄 + bag 폴더에 meta.json
# 환경: 이 스크립트는 ROS 환경을 정하지 않음. 지금 터미널 환경 그대로 씀 (메인 PC: 평소처럼 export 한 터미널,
#       젯슨: source ~/pinky_jetson_env.sh 한 터미널). ENV_FILE=<파일> 을 주면 먼저 source.
#       ROS 가 안 잡혀 있으면 /opt/ros/jazzy 를 source. 작업공간 install/setup.bash 는 항상 source
# 환경 변수: BAGS (bag·로그 폴더, 기본 ~/bags), CSV (결과 표, 기본 $BAGS/real_runs.csv), START (출발 표시, 주면 안 물음),
#            START_WAIT (출발 전 대기 초, 기본 3), LIMIT (한 회차 제한 초, 기본 240), NO_BAG=1 (녹화 안 함),
#            NOTE (표 note 에 덧붙일 말)
# 실행: cd ~/pinky_wall_parking && bash tools/real/run_case.sh AC_B_r 1 entry_gear:=-1
#       bash tools/real/run_case.sh none_ABC_f 2 pick:=2
# 기존 방식 (터미널 3 개: bag record / launch / service call) 도 그대로 쓸 수 있음
# 주의: 핑키에는 명령 끊김 정지가 없음. 끝날 때 cmd_vel 0 을 보내지만 손으로 멈출 준비

HERE=$(cd "$(dirname "$0")" && pwd)
REPO=$(cd "$HERE/../.." && pwd)
if [ $# -lt 2 ]; then
  echo "사용: bash tools/real/run_case.sh <CASE> <RUN> [launch 인자 ...]   예: AC_B_r 1 entry_gear:=-1"; exit 1
fi
CASE=$1; RUN=$2; shift 2
ARGS="$*"

if [ -n "${ENV_FILE:-}" ]; then
  if [ ! -f "$ENV_FILE" ]; then echo "ENV_FILE 없음: $ENV_FILE"; exit 1; fi
  source "$ENV_FILE"
fi
if ! command -v ros2 > /dev/null; then source /opt/ros/jazzy/setup.bash; fi
if [ ! -f "$REPO/install/setup.bash" ]; then echo "빌드 필요: $REPO/install/setup.bash 없음"; exit 1; fi
source "$REPO/install/setup.bash"

BAGS=${BAGS:-$HOME/bags}
CSV=${CSV:-$BAGS/real_runs.csv}
START_WAIT=${START_WAIT:-3}
LIMIT=${LIMIT:-240}
NAME=$(date +%Y%m%d_%H%M)_${CASE}_${RUN}
BAG=$BAGS/$NAME
LOG=$BAGS/$NAME.log
mkdir -p "$BAGS" || exit 1
if [ -e "$BAG" ] || [ -e "$LOG" ]; then echo "이미 있음: $BAG (1 분 뒤 다시 또는 RUN 바꾸기)"; exit 1; fi
COMMIT=$(git -C "$REPO" rev-parse --short HEAD 2> /dev/null)
if [ -n "$(git -C "$REPO" status --porcelain --untracked-files=no 2> /dev/null)" ]; then COMMIT="$COMMIT+수정"; fi
TOPICS="/camera/image_raw/compressed /odom /scan /cmd_vel /tf /tf_static /slot_search/state /slot_search/debug
        /slot_parallel/state /slot_parallel/path /slot_parallel/goal /slot_parallel/goal_size /slot_parallel/goal_cars"
END_PAT='slot parallel (DONE|FAIL)|slot search (FAIL|END)'
if [[ " $ARGS " == *" search_only:=true "* ]]; then END_PAT='slot search (DONE|FAIL)'; fi

echo "[run_case] $CASE $RUN | 인자: ${ARGS:-(없음)} | 커밋 $COMMIT"
echo "[run_case] ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0} STATIC_PEERS=${ROS_STATIC_PEERS:-없음} RANGE=${ROS_AUTOMATIC_DISCOVERY_RANGE:-기본}"
FREE_MB=$(df -Pm "$BAGS" | awk 'NR==2 {print $4}')
echo "[run_case] 저장: $BAG (남은 공간 ${FREE_MB} MB, 회당 약 450 MB (추정))"
if [ "${FREE_MB:-0}" -lt 2000 ]; then echo "[run_case] 남은 공간 2 GB 미만: 먼저 정리"; exit 1; fi

echo "[run_case] 핑키 토픽 확인 (최대 10 초)"
SEEN=$(timeout 10 ros2 topic list 2> /dev/null)
for t in /odom /scan /camera/image_raw/compressed; do
  if ! grep -qx "$t" <<< "$SEEN"; then echo "[run_case] $t 가 안 보임: 핑키 bringup·카메라·네트워크 확인"; exit 1; fi
done

if [ -z "${START:-}" ]; then
  read -r -p "출발 위치 옆 mm (Enter = 비움): " SIDE
  read -r -p "출발 위치 뒤 mm (Enter = 비움): " BACK
  START=""
  if [ -n "$SIDE$BACK" ]; then START="side${SIDE:-?}_back${BACK:-?}"; fi
fi

BAG_PID=""; LAUNCH_PID=""; STOPPED=""; HAND=""
wait_gone() {                                            # 프로세스가 끝날 때까지 (최대 $2 초)
  for _ in $(seq $(($2 * 2))); do kill -0 "$1" 2> /dev/null || return 0; sleep 0.5; done
  kill -TERM "$1" 2> /dev/null
}
stop_all() {                                             # 2 초 더 녹화 -> launch 멈춤 -> cmd_vel 0 -> 녹화 멈춤
  [ -n "$STOPPED" ] && return
  STOPPED=1
  sleep 2
  if [ -n "$LAUNCH_PID" ]; then kill -INT "$LAUNCH_PID" 2> /dev/null; wait_gone "$LAUNCH_PID" 10; fi
  timeout 5 ros2 topic pub -w 1 --once /cmd_vel geometry_msgs/msg/Twist "{}" > /dev/null 2>&1 \
    || echo "[run_case] 정지 명령 확인 못 함: 핑키가 움직이면 손으로 멈춤"
  if [ -n "$BAG_PID" ]; then kill -INT "$BAG_PID" 2> /dev/null; wait_gone "$BAG_PID" 10; fi
  wait 2> /dev/null
}
trap 'HAND=yes; echo; echo "[run_case] Ctrl+C: 멈춤"; stop_all' INT
set -m                                                   # 녹화·launch 를 따로 묶음: Ctrl+C 는 이 스크립트만 받고 순서대로 멈춤

if [ "${NO_BAG:-0}" != 1 ]; then
  # shellcheck disable=SC2086
  ros2 bag record -o "$BAG" $TOPICS > "$BAG.record.log" 2>&1 &
  BAG_PID=$!
fi
ros2 launch pinky_wall_parking_maneuver slot_parallel_real.launch.py "$@" > >(trap '' INT; exec tee "$LOG") 2>&1 &
LAUNCH_PID=$!

echo "[run_case] 노드 준비·녹화 시작 기다림 (최대 30 초)"
READY=""
for _ in $(seq 60); do
  [ -n "$STOPPED" ] && break
  n=$(grep -cE "slot_search ready|slot_parallel ready" "$LOG" 2> /dev/null)
  need=2; [[ " $ARGS " == *" search_only:=true "* ]] && need=1
  rec=1; [ -n "$BAG_PID" ] && { grep -q "Recording" "$BAG.record.log" 2> /dev/null || rec=0; }
  if [ "${n:-0}" -ge "$need" ] && [ "$rec" = 1 ]; then READY=1; break; fi
  sleep 0.5
done
if [ -z "$READY" ] && [ -z "$STOPPED" ]; then
  echo "[run_case] 준비 안 됨 (로그 $LOG, 녹화 $BAG.record.log)"; stop_all
fi

if [ -z "$STOPPED" ]; then
  for i in $(seq "$START_WAIT" -1 1); do echo "[run_case] 출발 $i"; sleep 1; done
  OK=""
  for _ in 1 2 3; do                                     # odom 이 아직 없으면 실패 -> 다시
    if ros2 service call /slot_search/start std_srvs/srv/Trigger 2>&1 | grep -q "success=True"; then OK=1; break; fi
    sleep 2
  done
  if [ -z "$OK" ]; then echo "[run_case] 출발 실패 (/slot_search/start)"; stop_all; fi
fi

T0=$SECONDS
while [ -z "$STOPPED" ]; do
  if grep -qE "$END_PAT" "$LOG" 2> /dev/null; then echo "[run_case] 끝: $(grep -oE "$END_PAT" "$LOG" | tail -1)"; break; fi
  if [ $((SECONDS - T0)) -ge "$LIMIT" ]; then echo "[run_case] 시간 제한 ${LIMIT} s"; break; fi
  if ! kill -0 "$LAUNCH_PID" 2> /dev/null; then echo "[run_case] launch 가 먼저 끝남"; break; fi
  sleep 1
done
stop_all
trap - INT

[ -n "$BAG_PID" ] && echo "[run_case] bag: $BAG ($(du -sh "$BAG" 2> /dev/null | cut -f1))"
NOTE_ALL=${NOTE:-}
[ -n "$HAND" ] && NOTE_ALL="손으로 멈춤 (Ctrl+C) ${NOTE_ALL}"
python3 "$HERE/run_summary.py" "$LOG" --case "$CASE" --run "$RUN" --bag "$([ -n "$BAG_PID" ] && echo "$BAG")" \
  --csv "$CSV" --start "$START" --args "$ARGS" --commit "$COMMIT" --note "$NOTE_ALL" --hand "${HAND:-no}" --ask
echo "[run_case] 로그 $LOG"
