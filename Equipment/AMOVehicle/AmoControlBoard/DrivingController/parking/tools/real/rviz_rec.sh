#!/usr/bin/env bash
# tools/real/rviz_rec.sh - 실물 주행 화면 보기 + 녹화: rviz (config/real_view.rviz) + 상태 글자 노드 + rviz 창 mp4 녹화
#
# 역할: 1. 상태 글자 노드 (state_text_node) 를 켜고, 상태가 바뀔 때마다 이 터미널에 시각과 함께 한 줄씩 보여 줌
#       2. rviz2 를 real_view.rviz 로 켬 (라이다, 로봇, 자취, 칸 goal, 계획 경로, 상태 글자, 카메라)
#       3. rviz 창이 뜨면 그 창이 있는 화면 영역만 ffmpeg (x11grab) 로 초당 FPS 장 녹화. 1 초마다 창 위치·크기를 보고
#          바뀌면 새 조각으로 이어 찍음 (창을 옮겨도 rviz 만), 최소화하면 멈춤. 끝나면 조각을 mp4 하나로 합침
#       4. Ctrl+C (또는 rviz 창 닫기) 면 녹화를 마무리 (mp4 닫기) 하고 노드·rviz 를 끔
# 환경: ROS 환경은 지금 터미널 그대로 (메인 PC: ROS_DOMAIN_ID=33, FASTDDS_BUILTIN_TRANSPORTS=LARGE_DATA export).
#       작업공간 install/setup.bash 는 항상 source. X11 화면 필요 (Wayland 는 검은 화면), ffmpeg, xwininfo
# 환경 변수: BAGS (저장 폴더, 기본 ~/bags), FPS (기본 10), CRF (화질, 기본 30 = 작게), NO_REC=1 (녹화 없이 보기만)
# 실행: cd ~/pinky_wall_parking && bash tools/real/rviz_rec.sh AC_B_r_2
# 주의: 화면 영역을 찍으므로 rviz 위에 다른 창을 겹쳐 놓으면 그 창이 찍힘 (가려진 창 내용은 X11 이 주지 않음).
#       뒤에 있는 창은 찍히지 않음. 창을 옮긴 뒤 다음 1 초 안의 몇 장은 옛 영역일 수 있음

REPO=$(cd "$(dirname "$0")/../.." && pwd)
if [ $# -lt 1 ]; then echo "사용: bash tools/real/rviz_rec.sh <이름>   예: AC_B_r_2"; exit 1; fi
if ! command -v ros2 > /dev/null; then source /opt/ros/jazzy/setup.bash; fi
if [ ! -f "$REPO/install/setup.bash" ]; then echo "빌드 필요: $REPO/install/setup.bash 없음"; exit 1; fi
source "$REPO/install/setup.bash"
if [ "${XDG_SESSION_TYPE:-x11}" != "x11" ] || [ -z "${DISPLAY:-}" ]; then echo "X11 화면이 아님: 녹화 불가"; exit 1; fi
CFG=$(ros2 pkg prefix pinky_wall_parking_maneuver)/share/pinky_wall_parking_maneuver/config/real_view.rviz
if [ ! -f "$CFG" ]; then echo "rviz 설정 없음: $CFG (빌드 확인)"; exit 1; fi

BAGS=${BAGS:-$HOME/bags}; FPS=${FPS:-10}; CRF=${CRF:-30}
NAME=$(date +%Y%m%d_%H%M)_$1
MP4=$BAGS/${NAME}_rviz.mp4; STATE_LOG=$BAGS/${NAME}_state.log
mkdir -p "$BAGS" || exit 1
echo "[rviz_rec] $NAME | 영상 $MP4 | 상태 기록 $STATE_LOG | 남은 공간 $(df -Pm "$BAGS" | awk 'NR==2 {print $4}') MB"

STATE_PG=""; RVIZ_PID=""; REC_PID=""; DONE=""; SEGS=()
join_segments() {                                        # 조각들을 첫 조각 크기로 맞춰 mp4 하나로
  local ok=() s w h n i inputs=() filt=""
  for s in "${SEGS[@]}"; do [ -s "$s" ] && ok+=("$s"); done
  n=${#ok[@]}
  [ "$n" -eq 0 ] && { echo "[rviz_rec] 녹화된 영상 없음"; return; }
  if [ "$n" -eq 1 ]; then mv "${ok[0]}" "$MP4"; else
    read -r w h <<< "$(ffprobe -v error -select_streams v:0 -show_entries stream=width,height -of csv=p=0 "${ok[0]}" | tr ',' ' ')"
    for i in $(seq 0 $((n - 1))); do
      inputs+=(-i "${ok[$i]}")
      filt+="[$i:v]scale=${w}:${h}:force_original_aspect_ratio=decrease,pad=${w}:${h}:(ow-iw)/2:(oh-ih)/2,setsar=1[v$i];"
    done
    for i in $(seq 0 $((n - 1))); do filt+="[v$i]"; done
    filt+="concat=n=${n}:v=1:a=0[out]"
    if ffmpeg -nostdin -loglevel error "${inputs[@]}" -filter_complex "$filt" -map "[out]" \
         -c:v libx264 -preset veryfast -crf "$CRF" -pix_fmt yuv420p "$MP4"; then rm -f "${ok[@]}"
    else echo "[rviz_rec] 조각 합치기 실패: 조각 파일 그대로 둠 (${ok[*]})"; return; fi
  fi
  echo "[rviz_rec] 영상 저장: $MP4 ($(du -h "$MP4" | cut -f1), 조각 $n 개)"
}
finish() {                                               # 녹화 마무리 (mp4 닫기) -> rviz -> 상태 노드
  [ -n "$DONE" ] && return
  DONE=1
  trap '' INT TERM                                       # 마무리 중 Ctrl+C 를 또 눌러도 끊기지 않게
  echo "[rviz_rec] 마무리 중 (녹화 닫기 + 조각 합치기, 몇 초)"
  if [ -n "$REC_PID" ]; then kill -INT "$REC_PID" 2> /dev/null; wait "$REC_PID" 2> /dev/null; fi
  join_segments                                          # 영상부터 먼저 저장
  [ -n "$RVIZ_PID" ] && stop_wait "$RVIZ_PID" rviz2
  [ -n "$STATE_PG" ] && stop_wait "-$STATE_PG" "상태 노드"   # 상태 노드 + 거르는 파이프 묶음 전체
  echo "[rviz_rec] 끝"
}
stop_wait() {                                            # INT -> 5 초 -> TERM -> 3 초 -> KILL (안 꺼져도 멈춰 있지 않게)
  local t sig
  for sig in INT TERM KILL; do
    kill -"$sig" -- "$1" 2> /dev/null || return 0
    for t in $(seq 10); do kill -0 -- "$1" 2> /dev/null || return 0; sleep 0.5; done
    echo "[rviz_rec] $2 가 $sig 로 안 꺼짐 -> 다음 신호"
  done
}
trap 'echo; echo "[rviz_rec] 멈춤"; finish; exit 0' INT TERM
set -m                                                   # 뒤에서 도는 것들을 따로 묶음: Ctrl+C 는 이 스크립트만 받고 순서대로 멈춤

RCUTILS_LOGGING_BUFFERED_STREAM=0 ros2 run pinky_wall_parking_maneuver state_text_node 2>&1 < /dev/null \
  | stdbuf -oL grep --line-buffered -E "state_text\]: (search|park) " \
  | stdbuf -oL sed -E 's/^\[INFO\] \[[0-9.]+\] \[state_text\]: /[상태] /' \
  | while IFS= read -r line; do echo "$(date +%H:%M:%S) $line" | tee -a "$STATE_LOG"; done &
STATE_PG=$(ps -o pgid= "$!" | tr -d ' ')
rviz2 -d "$CFG" > "$BAGS/${NAME}_rviz2.log" 2>&1 < /dev/null &
RVIZ_PID=$!

if [ "${NO_REC:-0}" = 1 ]; then echo "[rviz_rec] 녹화 없이 보기만 (Ctrl+C 로 끝)"; wait "$RVIZ_PID"; finish; exit 0; fi

WID=""
for _ in $(seq 40); do                                    # rviz 창 기다림 (최대 20 초)
  WID=$(xwininfo -root -tree 2> /dev/null | grep -E '"[^"]*RViz[^"]*":' | awk '{print $1}' | head -1)
  [ -n "$WID" ] && break
  kill -0 "$RVIZ_PID" 2> /dev/null || { echo "[rviz_rec] rviz 가 꺼짐: $BAGS/${NAME}_rviz2.log"; finish; exit 1; }
  sleep 0.5
done
if [ -z "$WID" ]; then echo "[rviz_rec] rviz 창을 못 찾음: 보기만 계속"; wait "$RVIZ_PID"; finish; exit 1; fi
sleep 2                                                  # 창이 자리 잡을 때까지
geom() {                                                 # rviz 창의 화면 위 영역 "X Y W H" (화면 밖은 잘라냄, 짝수), 안 보이면 빈 값
  local info x y w h
  info=$(xwininfo -id "$WID" 2> /dev/null) || return
  grep -q "IsViewable" <<< "$info" || return
  x=$(awk '/Absolute upper-left X/ {print $4}' <<< "$info"); y=$(awk '/Absolute upper-left Y/ {print $4}' <<< "$info")
  w=$(awk '/Width:/ {print $2}' <<< "$info"); h=$(awk '/Height:/ {print $2}' <<< "$info")
  [ "$x" -lt 0 ] && { w=$((w + x)); x=0; }; [ "$y" -lt 0 ] && { h=$((h + y)); y=0; }
  [ $((x + w)) -gt "$SW" ] && w=$((SW - x)); [ $((y + h)) -gt "$SH" ] && h=$((SH - y))
  w=$((w / 2 * 2)); h=$((h / 2 * 2))
  [ "$w" -ge 64 ] && [ "$h" -ge 64 ] && echo "$x $y $w $h"
}
SW=$(xwininfo -root | awk '/Width:/ {print $2}'); SH=$(xwininfo -root | awk '/Height:/ {print $2}')
SEGS=(); CUR=""
echo "[rviz_rec] 녹화 시작: rviz 창 영역만, ${FPS} fps. 창을 옮기면 따라감, 최소화하면 멈춤 (Ctrl+C 로 끝)"
while kill -0 "$RVIZ_PID" 2> /dev/null; do               # 1 초마다 창 영역 확인, 바뀌면 새 조각
  G=$(geom)
  if [ "$G" != "$CUR" ]; then
    if [ -n "$REC_PID" ]; then kill -INT "$REC_PID" 2> /dev/null; wait "$REC_PID" 2> /dev/null; REC_PID=""; fi
    CUR=$G
    if [ -n "$G" ]; then
      read -r X Y W H <<< "$G"
      SEG=$BAGS/${NAME}_seg${#SEGS[@]}.mp4; SEGS+=("$SEG")
      echo "[rviz_rec] 영역 ${W}x${H} @ ${X},${Y} (조각 ${#SEGS[@]})"
      ffmpeg -nostdin -loglevel error -f x11grab -framerate "$FPS" -video_size "${W}x${H}" -i "${DISPLAY}+${X},${Y}" \
        -c:v libx264 -preset veryfast -crf "$CRF" -pix_fmt yuv420p "$SEG" &
      REC_PID=$!
    else
      echo "[rviz_rec] rviz 창이 안 보임: 녹화 잠시 멈춤"
    fi
  fi
  sleep 1
done
finish
