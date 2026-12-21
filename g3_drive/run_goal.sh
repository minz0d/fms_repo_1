#!/usr/bin/env bash
# PC 3 compatibility alias. Only the integrated PC 2 controller accepts goals.
set -e
kit=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
echo '이 버전의 run_goal.sh는 기록 전용 모니터를 실행합니다.'
exec bash "$kit/run_monitor.sh"
