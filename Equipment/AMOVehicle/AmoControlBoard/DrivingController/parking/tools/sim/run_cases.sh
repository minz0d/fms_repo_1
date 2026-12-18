#!/usr/bin/env bash
# tools/sim/run_cases.sh - 시뮬 탐색 + 주차를 조건 목록 (cases/<묶음>.sh) 대로 돌리고 결과 표 만들기
#
# 역할: 조건마다 화면 없이 launch -> /slot_search/start 가 보이면 START_WAIT 초 뒤 호출
#       -> "EVAL DONE|STOP|FAIL" 또는 "slot search FAIL|END" 줄, 아니면 시간 제한 -> 종료 (로그 $OUT/<이름>_<회>.log)
#       시작 전 남은 시뮬 프로세스가 있으면 멈춤. 매 실행 뒤 평가용 이웃 tf (parked_<i>) 를 지움
#       (남으면 다음 실행 평가기가 없는 핑키를 이웃으로 봄, 12-04 확인)
# 시간 제한: 시뮬 시간 LIMIT_SIM 초 -> 벽시계 LIMIT_SIM / RTF 초 (1 배속에서 후진이 끊기던 문제, 12-04)
# 환경 변수: RTF (배속, 기본 2), EXTRA (추가 launch 인자, 예 "use_gpu:=false". {i} = 회차 번호 - 1, 예 학습 시드별 정책
#            policy_file:=.../ppo_c3_real_s{i}.npz), REPEAT (묶음 기본값 대신),
#            RESUME (1 = 같은 OUT 으로 다시 실행하면 끝난 회차 (로그에 끝 판정 줄) 는 건너뛰고 멈춘 회차부터. 기본 0 = 전부 다시),
#            OUT (결과 폴더, 기본 runs/<묶음>), DOMAIN (ROS_DOMAIN_ID, 기본 77. 다른 폴더의 시뮬과 동시에 돌릴 때 다른 값.
#            남은 프로세스 확인·이웃 tf 정리는 이 DOMAIN 의 프로세스만 봄)
# 묶음 파일이 바꿀 수 있는 값 (없으면 평행 칸 탐색 기본): LAUNCH (launch 파일), START_SRV (시작 서비스),
#   END_PAT (끝 판정 로그 글), SEED (1 = 회차 번호 k 를 seed:=k 로 넘김, 출발 흔들기), BAG_TOPICS (비우지 않으면 회마다
#   그 토픽들을 $OUT/<이름>_<회>_bag 에 녹화 = 학습 데이터. 녹화 구간 = 시작 서비스 직전 (녹화가 토픽을 모두 구독한 뒤)
#   ~ 끝 판정 줄. 끝나면 바로 TERM 으로 닫음: 배경 실행 (&) 은 INT 를 무시해서 INT 로는 안 꺼짐)
# 실행: cd ~/pinky_wall_parking && bash tools/sim/run_cases.sh slots             (묶음 전체)
#       bash tools/sim/run_cases.sh slots BC_A_f none_C_r                         (이름으로 고르기)
#       RTF=1 OUT=runs/slots_1x bash tools/sim/run_cases.sh slots                 (1 배속)
#       bash tools/sim/run_cases.sh slots --table                                 (다시 돌리지 않고 표만)
# 묶음: ls tools/sim/cases (rev, matrix, slots, start)
HERE=$(cd "$(dirname "$0")" && pwd)
cd "$HERE/../.." || exit 1
SET=${1:-}
if [ -z "$SET" ] || [ ! -f "$HERE/cases/$SET.sh" ]; then
  echo "묶음 이름 필요: $(cd "$HERE/cases" && ls | sed 's/\.sh$//' | tr '\n' ' ')"; exit 1
fi
shift
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=${DOMAIN:-77} ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST PYTHONNOUSERSITE=1
export PYTHONPATH=$PYTHONPATH:$HOME/venv/pinky_ros/lib/python3.12/site-packages
source install/setup.bash
set -u                                                   # ROS setup 파일은 set -u 에서 실패 -> source 뒤에 켬

LAUNCH=slot_parallel_sim.launch.py START_SRV=/slot_search/start SEED=0 BAG_TOPICS=""
END_PAT="EVAL (DONE|STOP|FAIL)|slot search (FAIL|END)"
STATE_PAT="(lot drive|slot search|slot parallel|perp park)"  # 진행 줄에 보일 상태
source "$HERE/cases/$SET.sh"                             # COMMON, CASES, REPEAT_DEFAULT (+ 위 값 바꾸기)
RTF=${RTF:-2}
EXTRA=${EXTRA:-} RESUME=${RESUME:-0}
REPEAT=${REPEAT:-$REPEAT_DEFAULT}
OUT=${OUT:-runs/$SET}
START_WAIT=5
LIMIT_SIM=480                                            # 시뮬 시간 한도 (2 배속 = 벽시계 240 s, 이전과 같음)
LIMIT=$(python3 -c "import math; print(math.ceil($LIMIT_SIM / $RTF))")
SIM_PAT='ros2 launch|pinky_mujoco|slot_parallel|slot_search|lot_drive|static_transform_publisher|parked_tf_node'

mine() {                                                 # 이름 패턴 $1 인 프로세스 중 이 DOMAIN 것만 (pid 목록)
  local p
  for p in $(pgrep -f "$1"); do
    tr '\0' '\n' < "/proc/$p/environ" 2> /dev/null | grep -qx "ROS_DOMAIN_ID=$ROS_DOMAIN_ID" && echo "$p"
  done
}

clean_tf() {                                             # 평가용 이웃 tf 지우기 (강제 종료 뒤 남는 것)
  local pids
  pids=$(mine "parked_tf_node")
  if [ -n "$pids" ]; then kill $pids 2> /dev/null; fi     # shellcheck disable=SC2086
  sleep 1
}

stop_group() {                                           # INT -> TERM -> KILL, 단계마다 15 s 기다림 (안 꺼지는 노드 대비)
  local pid=$1 sig
  for sig in INT TERM KILL; do
    kill -"$sig" -- "-$pid" 2> /dev/null
    for _ in $(seq 1 15); do
      kill -0 -- "-$pid" 2> /dev/null || break 2
      sleep 1
    done
    echo "  !! 종료 안 됨 ($sig): $(pgrep -g "$pid" -a | grep -v "^$pid " | cut -c60-220 | tr '\n' ';')"
  done
  wait "$pid" 2> /dev/null
  sleep 2
}

mkdir -p "$OUT"
if [[ " $* " != *" --table "* ]]; then
  clean_tf
  left=$(mine "$SIM_PAT")
  if [ -n "$left" ]; then
    echo "남은 시뮬 프로세스 (DOMAIN $ROS_DOMAIN_ID), 중단:"; ps -o pid=,args= -p "$(echo $left | tr " " ",")" | cut -c1-160; exit 1
  fi
  echo "묶음 $SET, DOMAIN $ROS_DOMAIN_ID, 배속 $RTF, 벽시계 한도 $LIMIT s, 반복 $REPEAT, 결과 $OUT, 추가 인자 '${EXTRA}'"
  for c in "${CASES[@]}"; do
    read -r tag args <<< "$c"
    if [ $# -gt 0 ] && [[ ! " $* " == *" $tag "* ]]; then continue; fi
    for k in $(seq 1 "$REPEAT"); do
      log="$OUT/${tag}_${k}.log"
      if [ "$RESUME" = 1 ] && grep -qE "$END_PAT" "$log" 2> /dev/null; then
        echo "=== ${tag}_${k}: 이미 끝남, 건너뜀 (RESUME=1)"; continue
      fi
      echo "=== ${tag}_${k}: $args $(date +%H:%M:%S)"
      seed=""
      if [ "$SEED" = 1 ]; then seed="seed:=$k"; fi
      # shellcheck disable=SC2086                        # 인자 목록은 공백으로 나눠야 함
      setsid ros2 launch pinky_wall_parking_maneuver "$LAUNCH" $COMMON $args $seed \
          rtf:="$RTF" viewer:=false ${EXTRA//\{i\}/$((k - 1))} < /dev/null > "$log" 2>&1 &
      pid=$!
      for _ in $(seq 1 60); do
        ros2 service list 2> /dev/null | grep -q "^$START_SRV$" && break
        sleep 1
      done
      sleep "$START_WAIT"
      bag=""
      if [ -n "$BAG_TOPICS" ]; then
        rm -rf "$OUT/${tag}_${k}_bag"
        # shellcheck disable=SC2086                      # 토픽 목록은 공백으로 나눠야 함
        setsid ros2 bag record --use-sim-time -o "$OUT/${tag}_${k}_bag" $BAG_TOPICS < /dev/null > "$log.bag" 2>&1 &
        bag=$!
        for _ in $(seq 1 20); do                         # 모든 토픽 구독 뒤 출발 (출발 순간부터 녹화)
          grep -q "All requested topics are subscribed" "$log.bag" && break
          sleep 1
        done
        grep -q "All requested topics are subscribed" "$log.bag" || echo "  !! 녹화가 20 s 안에 모든 토픽을 구독 못 함"
      fi
      timeout 10 ros2 service call "$START_SRV" std_srvs/srv/Trigger < /dev/null > /dev/null 2>&1
      for s in $(seq 1 "$LIMIT"); do
        grep -qE "$END_PAT" "$log" && break
        if [ $((s % 30)) = 0 ]; then
          echo "  ... $s s: $(grep -oE "$STATE_PAT [A-Z_]+" "$log" | tail -1)"
        fi
        sleep 1
      done
      grep -qE "$END_PAT" "$log" || echo "  !! 시간 제한 ($LIMIT s) 으로 종료"
      if [ -n "$bag" ]; then kill -TERM -- "-$bag" 2> /dev/null; wait "$bag" 2> /dev/null; fi
      stop_group "$pid"
      clean_tf
    done
  done
fi

python3 "$HERE/table.py" "$OUT"
