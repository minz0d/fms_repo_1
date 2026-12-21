# tools/sim/cases/lot_perp_search.sh - 주차장 v28 직각 주차 3b: 칸을 카메라·라이다로 찾아 전방 / 후방 주차
# run_cases.sh 가 source 함. 칸·이웃·회차는 lot_perp.sh (3a) 와 같음 = 같은 이름으로 3a (정답 칸) 결과와 비교
#   (두 결과 차이 = 칸 찾기 오차). 다른 점: 출발 = 주차장 길이 그 차로에 들어오는 자리 (N = 입구, M·P = U 턴
#   끝, lot_perp.search_line), lot_drive 가 차로를 탐색 속도로 달리고 perp_search 가 칸 확정, 카메라 켬
#   + 다 찬 줄 2 경우 (직각 칸 모두 핑키): N_full = 줄 끝 -> U 턴 -> 출구, M_full = 출구 차로 끝 = EXITED
#   임시 (12-10 사용자 결정): N 줄 입구 쪽 N7·N6 은 출발 바로 옆이라 카메라가 못 봄 -> 늘 주차된 칸으로
#   두고 시험 칸 N7 대신 N5 (처음 보이는 칸). 그림 board/lot_v28_tests/lot_v28_perp_3b_N_unseen_2026-12-10.png
#   임시 (12-10 23 시 사용자 결정): 출구 옆 줄 끝 칸 P7·M7 도 늘 주차된 칸 -> 시험 칸 P5·M5 (기둥 뒤 첫 칸)
# 실행: bash tools/sim/run_cases.sh lot_perp_search (54 + 2 x 3 = 60 회)
#       REPEAT=1 bash tools/sim/run_cases.sh lot_perp_search P3_f N3_r  (빠른 확인)
source "$(dirname "${BASH_SOURCE[0]}")/lot_perp.sh"
COMMON="$COMMON perp_search:=true"
END_PAT="EVAL (DONE|STOP|FAIL)|lot drive (EXITED|FAIL)"
BAG_TOPICS="$BAG_TOPICS /perp_search/debug /perp_search/state"
all=$(seq 3 23 | paste -sd,)
keep=()
for c in "${CASES[@]}"; do  # N7·P7·M7 시험 빼기 (임시)
  if [[ $c != N7_* && $c != P7_* && $c != M7_* ]]; then
    keep+=("$c")
  fi
done
CASES=("${keep[@]}")
for s in P5:7 M5:14 N5:21; do  # 대신 넣는 칸:장면 번호
  name=${s%%:*}
  parked=$(seq 3 23 | grep -vx "${s##*:}" | paste -sd,)
  for t in front:f rear:r; do
    CASES+=("${name}_${t##*:}  row:=${name:0:1} slot:=$name park_type:=${t%%:*} parked:=$parked")
  done
done
CASES+=("N_full  row:=N slot:=N1 park_type:=front parked:=$all"
        "M_full  row:=M slot:=M1 park_type:=front parked:=$all")
