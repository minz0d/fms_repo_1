#!/usr/bin/env bash
# PC 에서 실행. 팀 주행 코드 사본을 로봇의 새 폴더 /tmp/amode_g3_sangwon 에만 복사.
# 로봇의 ~/amode_basic_drive 등 기존 파일은 건드리지 않음. /tmp 는 로봇 재부팅 때 지워짐.
set -euo pipefail
kit=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
ip=${1:?로봇 IP}
team=$HOME/fms_repo_1/Equipment/AMOVehicle/AmoControlBoard/DrivingController/basic_drive
if ssh "pinky@$ip" 'test -e /tmp/amode_g3_sangwon'; then
    echo "이미 있음: $ip:/tmp/amode_g3_sangwon (그대로 사용)"; exit 0
fi
rsync -a --exclude __pycache__ --exclude '*.pyc' "$team"/ "pinky@$ip:/tmp/amode_g3_sangwon/"
echo "복사 완료: $ip:/tmp/amode_g3_sangwon"
