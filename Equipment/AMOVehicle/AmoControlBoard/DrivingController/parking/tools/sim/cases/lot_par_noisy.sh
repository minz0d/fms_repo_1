# tools/sim/cases/lot_par_noisy.sh - lot_par 와 같은 15 조건 x 3 회 + 칸 후보 실물 잡음 (학습 1단계 비교용)
# 조건·인자·녹화는 lot_par.sh 그대로 (그 파일을 읽음). 다른 것 하나: cand_noise:=true = 탐색 노드가 칸 후보를
#   실물처럼 흔듦 (cand_noise.py: 0.33 m 앞에서 보임 (시뮬 0.365), 회차 앞뒤 치우침 ±12 mm, 장마다 앞뒤 2 / 좌우 1.2 mm, 5 % 빠짐,
#   회차 10 % 가짜 줄 끝). 잡음 난수 = 회차 seed (같은 회차 = 같은 잡음, 룰과 학습 정책이 같은 잡음을 받음)
#   주행·라이다·경로 계산은 그대로. 근거: /mnt/project-files/results/learn/noise_table_real_2026-12-10.md
# 실행: bash tools/sim/run_cases.sh lot_par_noisy (45 회, 2 배속 약 2.5 시간 (추정))
#       ROS_DOMAIN_ID 는 run_cases 가 정함 (다른 시뮬과 동시에 돌리면 DOMAIN 으로 나눔)
source "$(dirname "${BASH_SOURCE[0]}")/lot_par.sh"
COMMON="$COMMON cand_noise:=true"
