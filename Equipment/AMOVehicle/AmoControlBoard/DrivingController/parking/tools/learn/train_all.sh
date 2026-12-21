#!/usr/bin/env bash
# tools/learn/train_all.sh - 비교할 방법 전부 학습 (모방, PPO, 모방→PPO, DQN x 시드 0~2 + PPO 후보 1 개 x 3 = 15 개)
# 역할: train.py 를 JOBS 개씩 동시에 돌리고, 하나 끝날 때마다 "done <방법> <시드> [후보 수] 시각" 을 화면에 냄.
#       로그는 runs/learn/log/<이름>.log. 끝난 뒤 정책을 npz 로 내보냄 (export_policy.py).
# 이어 하기: 중간에 멈춘 뒤 같은 명령을 다시 실행하면 끝난 모델은 건너뛰고 중간 저장부터 이어 학습 (train.py).
# 환경 변수: PY (파이썬, 기본 python3. WSL = ~/venv/pinky_learn/bin/python), JOBS (동시 개수, 기본 4)
# 실행: PYTHONPATH= PY=~/venv/pinky_learn/bin/python bash tools/learn/train_all.sh
HERE=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
PY=${PY:-python3} JOBS=${JOBS:-4} LOG="$HERE/../../runs/learn/log"
mkdir -p "$LOG"
cd "$HERE" || exit 1
RUNS=("bc 0" "bc 1" "bc 2" "ppo 0" "ppo 1" "ppo 2" "bc_ppo 0" "bc_ppo 1" "bc_ppo 2"
      "dqn 0" "dqn 1" "dqn 2" "ppo 0 1" "ppo 1 1" "ppo 2 1")
echo "학습 ${#RUNS[@]} 개, 동시 $JOBS 개, 로그 $LOG ($(date +%H:%M:%S))"
export PY LOG OMP_NUM_THREADS=1
printf '%s\n' "${RUNS[@]}" | xargs -P "$JOBS" -I{} bash -c '
  name=$(echo "{}" | tr " " _)
  if $PY train.py {} > "$LOG/$name.log" 2>&1; then echo "done {} $(date +%H:%M:%S)"
  else echo "!! 실패 {} (로그 $LOG/$name.log)"; fi'
if grep -L "저장\|이미 끝남" "$LOG"/*.log | grep -q .; then
  echo "!! 끝나지 않은 학습이 있음 (같은 명령을 다시 실행하면 이어서 함)"; exit 1
fi
"$PY" export_policy.py ../../runs/learn/*.zip
