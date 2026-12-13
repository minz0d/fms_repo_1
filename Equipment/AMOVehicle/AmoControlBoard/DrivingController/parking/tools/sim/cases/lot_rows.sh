# tools/sim/cases/lot_rows.sh - 줄 선택 룰 (rows:=N,PAR,P) 조건 묶음 (run_cases.sh 가 source)
#
# 역할: 입구에서 출발해 라이다로 N 줄 (N1~N3) 에 빈 칸이 보이면 N 줄 (직각), 아니면 평행 줄, 평행도 다 차면
#       U 턴 뒤 P 줄 (직각), 거기도 없으면 출구. 줄마다 빈 칸 유무를 바꿔 맞는 줄·칸에 주차하는지 봄
#       (lot_rows.py, 판단 기록 = lot_drive/debug 의 decision row). 나중 학습 (줄 선택) 과 비교할 기준.
# 시나리오: N4~N7, P7, M 줄은 늘 주차됨 (12-10, 12-11 사용자 결정). 이름 = <빈 칸>_<f 전방 / r 후방>,
#           slot = 주차해야 맞는 칸 (평가 정답). 칸 번호 = 장면 parked 순서: A B C = 0 1 2,
#           P1~P7 = 3~9, M1~M7 = 10~16, N1~N7 = 17~23
# 알려진 한계: P5 는 3b 탐색이 못 찾음 (12-10 묶음 0/6, 원인 미확인) -> P5 조건은 실패 예상
# 실행: bash tools/sim/run_cases.sh lot_rows              (12 조건 x 3 회 = 36 회, 약 40 분)
#       REPEAT=1 bash tools/sim/run_cases.sh lot_rows N2_r A_f P1_f full   (빠른 확인)
source "$(dirname "${BASH_SOURCE[0]}")/lot_par.sh"       # COMMON, 녹화 토픽, 시작 서비스
COMMON="$COMMON rows:=N,PAR,P pick:=1"
END_PAT="EVAL (DONE|STOP|FAIL)|lot drive (EXITED|FAIL)"
BAG_TOPICS="$BAG_TOPICS /perp_park/state /perp_park/path"
for r in N P; do                                         # 직각 줄마다 탐색 노드 (rows 의 직각 줄과 같게)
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
       "N1_A_f    slot:=N1 park_type:=front entry_gear:=1  parked:=$(free 17 0)"
       "A_f       slot:=A  park_type:=front entry_gear:=1  parked:=$(free 0)"
       "B_r       slot:=B  park_type:=front entry_gear:=-1 parked:=$(free 1)"
       "C_f       slot:=C  park_type:=front entry_gear:=1  parked:=$(free 2)"
       "P1_f      slot:=P1 park_type:=front entry_gear:=1  parked:=$(free 3)"
       "P3_r      slot:=P3 park_type:=rear  entry_gear:=1  parked:=$(free 5)"
       "P5_f      slot:=P5 park_type:=front entry_gear:=1  parked:=$(free 7)"
       "P1_P3_f   slot:=P1 park_type:=front entry_gear:=1  parked:=$(free 3 5)"
       "full      slot:=A  park_type:=front entry_gear:=1  parked:=$(seq 0 23 | paste -sd,)")
