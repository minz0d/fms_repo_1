#!/usr/bin/env bash
# 새 로봇용 실행 폴더 만들기 (원본 폴더와 로봇의 기존 파일은 건드리지 않음).
#  사용: bash make_robot_kit.sh <ROS_DOMAIN_ID> <로봇이름> [원본 키트 폴더] [카메라 보정 yaml]
#   예:  bash make_robot_kit.sh 31 e039
#        bash make_robot_kit.sh 31 e039 ~/fms_repo_1/g3_drive ~/calib/pinky_e039.yaml
#  만드는 것:
#   ~/amode_pc/pc_env_d<ID>.sh   : ~/amode_pc/pc_env.sh 사본, ROS_DOMAIN_ID 만 변경
#   <원본>_<이름>/                : 원본 사본. 도메인 변경, 전용 pc_env, tmux 세션 amode_pc<ID>,
#                                   가드는 로봇 /tmp/amode_g3_sangwon 사본에서 실행,
#                                   send_guard.sh (가드 코드 사본을 로봇 /tmp 로만 복사)
set -euo pipefail
dom=${1:?ROS_DOMAIN_ID}; name=${2:?로봇 이름}
here=$(cd -P "$(dirname "${BASH_SOURCE[0]}")" && pwd)
src=${3:-$here}
calib=${4:-}
[[ "$dom" =~ ^[0-9]+$ ]] || { echo "도메인은 숫자" >&2; exit 1; }
[[ -f "$src/run_drive_udp.sh" ]] || { echo "키트 폴더가 아님: $src" >&2; exit 1; }
dst=${src%/}_$name
[[ ! -e "$dst" ]] || { echo "이미 있음: $dst (지우지 않음)" >&2; exit 1; }
env=$HOME/amode_pc/pc_env_d$dom.sh
if [[ ! -e "$env" ]]; then
    base_env=$HOME/amode_pc/pc_env_d31.sh
    [[ -r "$base_env" ]] || base_env=$src/runtime/pc_env.sh
    [[ -r "$base_env" ]] || { echo "pc_env.sh 없음 (~/amode_pc 또는 runtime)" >&2; exit 1; }
    mkdir -p "$HOME/amode_pc"
    sed -E "s/ROS_DOMAIN_ID=[0-9]+/ROS_DOMAIN_ID=$dom/g" "$base_env" > "$env"
    echo "만들어짐: $env"
fi
cp -a "$src" "$dst"
find "$dst" -name __pycache__ -prune -exec rm -rf {} +
cd "$dst"
for f in *.sh overlay/*.sh; do
    sed -i -E \
        -e "s#\\\$HOME/amode_pc/pc_env\\.sh#\$HOME/amode_pc/pc_env_d$dom.sh#g" \
        -e "s#\"\\\$AMODE_PC/pc_env\\.sh\"#\"\$AMODE_PC/pc_env_d$dom.sh\"#g" \
        -e "s#\\\$\\{AMODE_PC_ENV:-\\\$kit/deps/pc_env\\.sh\\}#\$HOME/amode_pc/pc_env_d$dom.sh#g" \
        -e "s/ROS_DOMAIN_ID=31\b/ROS_DOMAIN_ID=$dom/g" \
        -e "s/\"\\\$ROS_DOMAIN_ID\" == 30 \]\]/\"\$ROS_DOMAIN_ID\" == $dom ]]/g" \
        -e "s/ROS_DOMAIN_ID:-30\}/ROS_DOMAIN_ID:-$dom}/g" \
        "$f"
done
sed -i -e "s/^session=amode_pc\$/session=amode_pc$dom/" run_localization.sh
sed -i -e "s/ROS_DOMAIN_ID=31/ROS_DOMAIN_ID=$dom/g" preflight.py
sed -i -e "0,/echo 'G3 CAMERA FIRST | /s//echo 'G3 CAMERA FIRST | DOMAIN $dom ($name) | /" run_drive_udp.sh
sed -i -E 's#^cd "\$HOME/amode_basic_drive"$#cd /tmp/amode_g3_sangwon || { echo "로봇에 /tmp/amode_g3_sangwon 이 없습니다. PC 에서 send_guard.sh 를 먼저 실행하세요." >\&2; exit 1; }#' pinky_guard.sh
grep -q '^cd /tmp/amode_g3_sangwon' pinky_guard.sh || { echo "pinky_guard.sh 수정 실패" >&2; exit 1; }
if [[ -n "$calib" ]]; then
    [[ -r "$calib" ]] || { echo "보정 파일 없음: $calib" >&2; exit 1; }
    sed -i -E "s#^calib=.*#calib=$calib#" run_drive_udp.sh
fi
team_line=$(grep -m1 '^team=' run_drive_udp.sh)
cat > send_guard.sh <<EOS
#!/usr/bin/env bash
# PC 에서 실행. 팀 주행 코드 사본을 로봇의 새 폴더 /tmp/amode_g3_sangwon 에만 복사.
# 로봇의 ~/amode_basic_drive 등 기존 파일은 건드리지 않음. /tmp 는 로봇 재부팅 때 지워짐.
set -euo pipefail
kit=\$(cd "\$(dirname "\${BASH_SOURCE[0]}")" && pwd)
ip=\${1:?로봇 IP}
$team_line
if ssh "pinky@\$ip" 'test -e /tmp/amode_g3_sangwon'; then
    echo "이미 있음: \$ip:/tmp/amode_g3_sangwon (그대로 사용)"; exit 0
fi
rsync -a --exclude __pycache__ --exclude '*.pyc' "\$team"/ "pinky@\$ip:/tmp/amode_g3_sangwon/"
echo "복사 완료: \$ip:/tmp/amode_g3_sangwon"
EOS
chmod +x send_guard.sh
echo "== 남은 기본값(없어야 정상)"
grep -nE 'ROS_DOMAIN_ID[^0-9]*30\b|pc_env\.sh"|== 30 ' *.sh overlay/*.sh preflight.py | grep -v "pc_env_d$dom" || echo "  없음"
bash check.sh
echo "만들어짐: $dst"
