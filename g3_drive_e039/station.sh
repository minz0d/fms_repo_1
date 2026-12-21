#!/usr/bin/env bash
# Laptop only. No ROS imports for list/show. The location script sources its own environment.
set -eo pipefail
kit=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
case "${1:-}" in
    report) shift; exec python3 -BISu "$kit/station_report_z20.py" "$@" ;;
    locate|goal|preview|prepare|verify)
        exec 8>>"${XDG_RUNTIME_DIR:-/tmp}/amode-g3-station-$(id -u).lock"
        flock -n 8 || { echo '정류장 요청이 이미 진행 중입니다.' >&2; exit 1; }
        ;;
esac
case "${1:-}" in
    goal|preview|prepare)
        source "$HOME/amode_pc/pc_env_d31.sh"
        [[ "${ROS_DOMAIN_ID:-}" == 30 ]] || { echo 'ROS_DOMAIN_ID=30을 확인하세요.' >&2; exit 1; }
        export FASTDDS_BUILTIN_TRANSPORTS=UDPv4 PYTHONNOUSERSITE=1
        exec python3 -BPu "$kit/station.py" "$@"
        ;;
    *) exec python3 -BISu "$kit/station.py" "$@" ;;
esac
