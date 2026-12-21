#!/usr/bin/env bash
# Run on the laptop. The previous Pinky sender/guard must be stopped first.
set -euo pipefail
kit=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
ip=${1:-}
[[ "$ip" =~ ^([0-9]{1,3}\.){3}[0-9]{1,3}$ ]] || {
    echo '사용법  bash connect_pinky.sh <Pinky IPv4 주소>' >&2
    exit 2
}
cmd=$(python3 -BIS -c 'import shlex,sys; print(shlex.quote(sys.stdin.read()))' < "$kit/pinky_guard.sh")
exec ssh -t -o ServerAliveInterval=5 -o ServerAliveCountMax=2 "pinky@$ip" "bash -c $cmd"
