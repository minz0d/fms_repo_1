#!/usr/bin/env bash
# Laptop only. Neither the recorder nor the probes send any motion commands.
set -eo pipefail
kit=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
source "$HOME/amode_pc/pc_env_d31.sh"
export ROS_DOMAIN_ID=31 FASTDDS_BUILTIN_TRANSPORTS=UDPv4 PYTHONNOUSERSITE=1
exec 9<"$kit/run_diag.sh"
flock -n 9 || { echo '진단 창이 이미 실행 중입니다.'; exit 1; }
exec python3 -Bu "$kit/link_session.py" "$@"
