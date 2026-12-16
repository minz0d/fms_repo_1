#!/usr/bin/env bash
# One-shot relocalization on the final survey, from any PC terminal.
set -eo pipefail
kit=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
source "${AMODE_PC_ENV:-$kit/deps/pc_env.sh}"
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4 AMODE_WHEEL_TOPIC=/odom
export PYTHONPATH="$AMODE_PH/baseline_e086_20261208/auto_localization${PYTHONPATH:+:$PYTHONPATH}"
if [[ "${1:-}" == "--help" || "${1:-}" == "-h" ]]; then
    exec python3 -B "$kit/relocalize_hint.py" "$@"
fi
for node in /map_server /amcl; do
    state=$(timeout 6 ros2 lifecycle get "$node") || state=unavailable
    [[ "$state" == "active [3]" ]] || {
        echo "$node ($state). 먼저 PC에서 run_localization.sh를 실행하세요." >&2
        exit 1
    }
done
exec 9>"${XDG_RUNTIME_DIR:-/tmp}/amode-field-relocalize-$(id -u).lock"
flock -n 9 || { echo '자동 위치추정이 이미 실행 중입니다.' >&2; exit 1; }
exec python3 -B "$kit/relocalize_hint.py" "$@"
