#!/usr/bin/env bash
# PC 3. Observation only. PC 2 owns the RViz goal and the mission.
set -e
kit=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
source "$HOME/amode_pc/pc_env_d31.sh"
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4 PYTHONNOUSERSITE=1
exec python3 -Bu "$kit/g3_monitor.py"
