#!/usr/bin/env bash
set -euo pipefail

laptop_ip=${1:?Usage: bash test_pinky_camera.sh LAPTOP_IP [PINKY_SSH_HOST]}
pinky_host=${2:-pinky@192.168.4.1}
project_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
if [[ ! $laptop_ip =~ ^[0-9]{1,3}(\.[0-9]{1,3}){3}$ ]]; then
  printf 'Enter the laptop IPv4 address.\n' >&2
  exit 2
fi

capture_script=$(cat <<'PINKY'
set -eu
mkdir -p /tmp/amo-ai-test
cd /tmp/amo-ai-test
tar -xf -

total=10
sent=0
for ((i = 1; i <= total; i++)); do
  rpicam-still -n -t 1200 --width 640 --height 480 --rotation 180 -o live.jpg \
    >camera.log 2>&1 || { cat camera.log >&2; exit 1; }

  cat live.jpg
  printf '\n--- 사진 %s/%s ---\n' "$i" "$total" >&2
  if python3 send_image.py live.jpg --all --host "$AMO_TEST_LAPTOP_IP" >&2; then
    sent=$((sent + 1))
  else
    printf '사진 %s/%s 전송 실패. 다음 사진으로 넘어갑니다.\n' "$i" "$total" >&2
  fi
done

printf '\nVision 세 곳 수신 확인: %s/%s장\n' "$sent" "$total" >&2
[[ $sent == "$total" ]]
PINKY
)

tar -C "$project_dir" -cf - send_image.py protocol.py |
  ssh -T -o ConnectTimeout=5 -- "$pinky_host" "AMO_TEST_LAPTOP_IP=$laptop_ip; $capture_script" |
  ffplay -loglevel error -an -autoexit -window_title 'Pinky Camera' \
    -f mjpeg -framerate 1 -probesize 32 -analyzeduration 0 -i pipe:0
