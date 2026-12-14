#!/usr/bin/env bash
# tools/sim/video_rec.sh - 영상용 녹화: 대표 5 조건을 MuJoCo 화면을 띄워 돌리면서 그 창을 ffmpeg 로 녹화 (X11)
#
# 조건: sim_slots.sh 와 같은 공통 인자 (지연 켬, 출발 = 첫 구분선 490 mm 뒤) + viewer:=true.
#   이름 = <번호>_<채워진 칸>_<주차할 칸>_<f 전진 / r 후진>
# 한 번: launch -> /slot_search/start 가 보이면 MuJoCo 창 위치·크기를 xwininfo 로 읽어 그 영역 녹화 시작
#        -> START_WAIT 초 뒤 탐색 시작 -> "EVAL ..." 줄 -> 3 초 뒤 녹화·시뮬 종료
# 주의: 녹화는 화면의 그 영역을 그대로 찍는다 -> 도는 동안 MuJoCo 창을 옮기거나 다른 창으로 가리지 말 것
#       (터미널은 다른 모니터에 두기). 창이 안 보이면 그 조건은 녹화 없이 넘어감
#       실행 뒤마다 평가용 이웃 tf (parked_<i>) 를 지움 (남으면 다음 실행 평가가 틀어짐, 12-04)
# 결과: $OUT/<이름>.mkv, $OUT/<이름>.log, 끝나면 $OUT.tgz (채팅에 첨부할 파일)
# 실행: cd ~/pinky_wall_parking && bash tools/sim/video_rec.sh            (5 회, 1 배속, 약 10 분)
#       bash tools/sim/video_rec.sh 2_BC_A_f                                   (이름으로 고르기)
cd "$(dirname "$0")/../.." || exit 1
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=77 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST PYTHONNOUSERSITE=1
export PYTHONPATH=$PYTHONPATH:$HOME/venv/pinky_ros/lib/python3.12/site-packages
source install/setup.bash
set -u                                                   # ROS setup 파일은 set -u 에서 실패 -> source 뒤에 켬

START_WAIT=4
LIMIT=240
FPS=30
OUT=${OUT:-runs/sim_video}
COMMON="scene:=scene_line_parallel_230_dark_w10_slots.yaml slot_length:=0.230 style:=multi keep_lines:=true
        lidar_model:=real_c1 tol_x:=0.005 line_margin:=0.006 search:=true eval:=true viewer:=true
        drive_model:=real_pinky1 max_dist:=0.9 start_x:=-0.235"
#        이름         launch 인자
CASES=("1_AC_B_f     parked:=0,2  pick:=1 slot_x:=0.600 entry_gear:=1"
       "2_BC_A_f     parked:=1,2  pick:=1 slot_x:=0.370 entry_gear:=1"
       "3_AB_C_r     parked:=0,1  pick:=1 slot_x:=0.830 entry_gear:=-1"
       "4_B_C_r      parked:=1    pick:=2 slot_x:=0.830 entry_gear:=-1"
       "5_none_B_f   parked:=none pick:=2 slot_x:=0.600 entry_gear:=1")

stop_group() {                                           # INT -> TERM -> KILL, 단계마다 15 s 기다림
  local pid=$1 sig
  for sig in INT TERM KILL; do
    kill -"$sig" -- "-$pid" 2> /dev/null
    for _ in $(seq 1 15); do
      kill -0 -- "-$pid" 2> /dev/null || break 2
      sleep 1
    done
    echo "  !! 종료 안 됨 ($sig): pid $pid"
  done
  wait "$pid" 2> /dev/null
  sleep 2
}

window() {                                               # MuJoCo 창 -> "X Y W H" (짝수 크기), 없으면 빈 줄
  local id
  id=$(xwininfo -root -tree 2> /dev/null | grep '"MuJoCo' | head -1 | awk '{print $1}')
  [ -n "$id" ] || return 0
  xwininfo -id "$id" | awk '/Absolute upper-left X/ {x=$4} /Absolute upper-left Y/ {y=$4}
                            /Width:/ {w=$2} /Height:/ {h=$2} END {print x, y, int(w / 2) * 2, int(h / 2) * 2}'
}

pkill -f "static_transform_publisher.*parked_" 2> /dev/null
n=$(pgrep -fc 'ros2 launch|pinky_mujoco|slot_parallel|slot_search|static_transform_publisher')
if [ "$n" != 0 ]; then echo "남은 시뮬 프로세스 $n 개, 중단"; exit 1; fi
mkdir -p "$OUT"
for c in "${CASES[@]}"; do
  read -r tag args <<< "$c"
  if [ $# -gt 0 ] && [[ ! " $* " == *" $tag "* ]]; then continue; fi
  log="$OUT/$tag.log"
  rm -f "$OUT/$tag.mkv"
  echo "=== $tag: $args"
  # shellcheck disable=SC2086                            # 인자 목록은 공백으로 나눠야 함
  setsid ros2 launch pinky_wall_parking_maneuver slot_parallel_sim.launch.py $COMMON $args \
      < /dev/null > "$log" 2>&1 &
  pid=$!
  for _ in $(seq 1 60); do
    ros2 service list 2> /dev/null | grep -q "^/slot_search/start$" && break
    sleep 1
  done
  geo=""
  for _ in $(seq 1 20); do
    geo=$(window)
    [ -n "$geo" ] && break
    sleep 1
  done
  rec=""
  if [ -n "$geo" ]; then
    read -r x y w h <<< "$geo"
    echo "    window $w x $h at ($x, $y)"
    setsid ffmpeg -y -loglevel error -f x11grab -framerate "$FPS" -video_size "${w}x${h}" -i "$DISPLAY+$x,$y" \
        -c:v libx264 -preset veryfast -crf 20 -pix_fmt yuv420p "$OUT/$tag.mkv" < /dev/null > "$OUT/$tag.ffmpeg.log" 2>&1 &
    rec=$!
  else
    echo "    !! MuJoCo 창을 찾지 못함 -> 녹화 없이 진행"
  fi
  sleep "$START_WAIT"
  timeout 10 ros2 service call /slot_search/start std_srvs/srv/Trigger < /dev/null > /dev/null 2>&1
  for _ in $(seq 1 "$LIMIT"); do
    grep -qE "EVAL (DONE|STOP|FAIL)|slot search (FAIL|END)" "$log" && break
    sleep 1
  done
  sleep 3                                                # 끝 자세를 조금 더 남김
  [ -n "$rec" ] && stop_group "$rec"
  stop_group "$pid"
  pkill -f "static_transform_publisher.*parked_" 2> /dev/null
  echo "    $(grep -o -E "EVAL (DONE|STOP|FAIL)[^|]*|slot search (FAIL|END)" "$log" | head -1)"
  echo "    $(ls -la "$OUT/$tag.mkv" 2> /dev/null | awk '{print $5, $9}')"
done
tar czf "$OUT.tgz" -C "$(dirname "$OUT")" "$(basename "$OUT")"
ls -la "$OUT.tgz"
