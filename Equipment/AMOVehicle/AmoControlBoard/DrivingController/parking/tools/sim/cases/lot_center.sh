# tools/sim/cases/lot_center.sh - 차로 가운데 주행 (화살표 주행) 조건 묶음 (run_cases.sh 가 source)
#
# 역할: 입구 화살표 40 cm 뒤에서 출발 -> 입구 화살표로 지도 자세 고침 -> 차로 가운데를 달리며 라이다로 양쪽 칸
#       (N, 평행) 을 보고 먼저 닿는 빈 칸의 줄로 -> 없으면 U 턴 -> 아래 차로 (P, M) 도 같은 규칙 -> 없으면 출구
#       (lot_center.py, lot_lower.py, 판단 기록 = lot_drive/debug 의 row_pick). 예전 줄 선택 룰 묶음 (lot_rows.sh) 과
#       공통 12 조건을 같은 지표로 비교하고 (tools/sim/compare.py), 새 규칙에서만 갈 수 있는 칸 조건을 더함.
# 시나리오: 이름 = <빈 칸>_<f 전방 / r 후방>, slot = 주차해야 맞는 칸 (평가 정답). 이름이 full / _exit 면 출구
#           (EXITED) 가 정답 (lot_summary). 칸 번호 = 장면 parked 순서: A B C = 0 1 2, P1~P7 = 3~9, M1~M7 = 10~16,
#           N1~N7 = 17~23. P7 은 늘 주차. N7 은 늘 지나감 (12-14 사용자 결정: 출발 40 cm 뒤에서도 못 닿음) ->
#           N7_exit = 출구가 정답. N1_A_f 의 정답은 A (먼저 닿는 칸, lot_rows.sh 의 예전 정답은 N1).
#           M2_f, M5_r = 12-15 새로 넣은 M 줄 조건 (예전 묶음은 M 늘 주차)
# 실행: RESUME=1 OUT=runs/center bash tools/sim/run_cases.sh lot_center  (17 조건 x 3 회 = 51 회, 약 2~2.5 시간)
#       끊기면 같은 명령을 다시 실행 = 끝난 회차는 건너뜀 (RESUME=1)
source "$(dirname "${BASH_SOURCE[0]}")/lot_par.sh"       # COMMON, 녹화 토픽, 시작 서비스
COMMON="$COMMON rows:=N,PAR,P,M pick:=1 entry_back:=0.4 arrows:=fix center:=true"
END_PAT="EVAL (DONE|STOP|FAIL)|lot drive (EXITED|FAIL)"
BAG_TOPICS="$BAG_TOPICS /perp_park/state /perp_park/path /lot_arrow/seen"
for r in N P M; do                                       # 직각 줄마다 탐색 노드 (rows 의 직각 줄과 같게)
  BAG_TOPICS="$BAG_TOPICS /perp_search_$r/debug /perp_search_$r/state /perp_search_$r/frame"
done
free() {                                                 # 빈 칸 번호들 -> parked 인자 (나머지 모두 주차)
  local keep
  keep=$(printf '%s\n' "$@")
  seq 0 23 | grep -vxF "$keep" | paste -sd,
}
CASES=("N3_f      slot:=N3 park_type:=front entry_gear:=1  parked:=$(free 19)"
       "N2_r      slot:=N2 park_type:=rear  entry_gear:=1  parked:=$(free 18)"
       "N1_f      slot:=N1 park_type:=front entry_gear:=1  parked:=$(free 17)"
       "N1_A_f    slot:=A  park_type:=front entry_gear:=1  parked:=$(free 17 0)"
       "A_f       slot:=A  park_type:=front entry_gear:=1  parked:=$(free 0)"
       "B_r       slot:=B  park_type:=front entry_gear:=-1 parked:=$(free 1)"
       "C_f       slot:=C  park_type:=front entry_gear:=1  parked:=$(free 2)"
       "P1_f      slot:=P1 park_type:=front entry_gear:=1  parked:=$(free 3)"
       "P3_r      slot:=P3 park_type:=rear  entry_gear:=1  parked:=$(free 5)"
       "P5_f      slot:=P5 park_type:=front entry_gear:=1  parked:=$(free 7)"
       "P1_P3_f   slot:=P1 park_type:=front entry_gear:=1  parked:=$(free 3 5)"
       "full      slot:=A  park_type:=front entry_gear:=1  parked:=$(seq 0 23 | paste -sd,)"
       "N5_f      slot:=N5 park_type:=front entry_gear:=1  parked:=$(free 21)"
       "N6_f      slot:=N6 park_type:=front entry_gear:=1  parked:=$(free 22)"
       "N7_exit   slot:=N7 park_type:=front entry_gear:=1  parked:=$(free 23)"
       "M2_f      slot:=M2 park_type:=front entry_gear:=1  parked:=$(free 11)"
       "M5_r      slot:=M5 park_type:=rear  entry_gear:=1  parked:=$(free 14)")
