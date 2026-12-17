# Pinky G3 팀원 실행 안내 · c2.27z17_codex

`final_driving`의 실행 폴더는 [g3_drive](./)입니다. 2026년 12월 17일에 사용한 z17의 주행기, 가드, 지도, RViz 설정을 함께 사용하세요. 이전 버전에서 켜 둔 가드와 주행기는 주행 해제와 바퀴 정지를 확인한 뒤 종료하세요. 두 프로세스 모두 z17로 다시 시작해야 합니다.

> **사람과 다른 로봇이 없는 통제된 모형 트랙 전용입니다.** 기본 설정에서 전방 장애물 자동 정지가 꺼져 있습니다. 라이다 상태 검사는 계속 동작합니다. 전원을 즉시 차단할 수 있게 준비하세요. 동일 네트워크에서 다른 로봇이 같은 ROS 도메인을 사용하면 구동을 허용하지 마세요.

## 처음 받는 PC

Ubuntu 24.04, ROS 2 Jazzy, Fast DDS, Nav2, RViz2, tmux, Docker, Python 3.12와 NumPy, SciPy, Pillow, PyYAML, OpenCV가 필요합니다. 비전 패키지와 메시지가 설치된 Docker 이미지 `amode-lane-v4:jazzy-cpu`는 별도로 준비하세요. 이미지를 다른 이름으로 갖고 있다면 `AMODE_VISION_IMAGE`에 태그를 지정하세요.

아래는 새 PC에서 원본 스크립트가 찾는 경로를 연결하는 예입니다. `~/fms_repo_1`에 기존 작업이 있으면 그대로 두고 별도 경로에서 클론하세요. 이때 기존 `~/fms_repo_1/Equipment/AMOVehicle/AmoControlBoard/DrivingController/basic_drive`도 `team.sha256`과 일치해야 합니다.

```bash
git clone --single-branch --branch final_driving https://github.com/sesac-robotics/fms_repo_1.git ~/fms_repo_1
cd ~/fms_repo_1/g3_drive
```

아래 블록은 PC의 누락된 경로만 연결하고 원본 74개 파일과 주행 의존성을 검사합니다. ROS 노드나 모터를 시작하지 않습니다. 이미 있는 경로는 그대로 두므로 서로 다른 설치가 섞이지 않도록 출력된 경로를 확인하세요.

```bash
(
  set -e
  K=$(pwd -P)
  test -f "$K/Z17_RUN.md"
  sha256sum --quiet -c Z17_SOURCE.sha256
  B="$HOME/amode_pc/pinky_home/baseline_e086_20261208"
  D="$HOME/Documents/ChatGPT/amode/deliverables"
  mkdir -p "$B" "$D" "$HOME/calib"
  link_missing() {
    if [[ -e "$2" || -L "$2" ]]; then
      printf '기존 경로 유지  %s\n' "$2"
    else
      ln -sT -- "$1" "$2"
    fi
  }
  link_missing "$K/runtime/pc_env.sh" "$HOME/amode_pc/pc_env.sh"
  link_missing "$K/runtime/turns_patch" "$HOME/amode_pc/turns_patch"
  link_missing "$K/runtime/amcl.yaml" "$B/nav2_e086_generated.yaml"
  link_missing "$K/runtime/auto_localization" "$B/auto_localization"
  link_missing "$K/runtime/calibration/pinky_de7b.yaml" "$HOME/calib/pinky_de7b.yaml"
  link_missing "$K" "$D/g3_goal_20261215_c227z17_codex"
  bash "$K/check.sh"
)
```

## 로봇별 준비

- **de7b**는 기본 도메인 30과 `~/calib/pinky_de7b.yaml`을 사용합니다. Pinky의 `~/amode_basic_drive/amode_drive`에는 [기본 주행 패키지](../Equipment/AMOVehicle/AmoControlBoard/DrivingController/basic_drive/amode_drive/)가 필요합니다. 가드와 카메라는 노트북의 `connect_pinky.sh`에서 함께 시작합니다.
- **다른 로봇**에서는 해당 로봇의 보정값과 별도 도메인을 사용하세요. 기존 팀원 도구 [make_robot_kit.sh](make_robot_kit.sh)는 로봇별 사본을 만듭니다. 예를 들어 e039의 도메인이 31이고 카메라 회전, 해상도, 장착 위치가 기존 보정 조건과 일치할 때만 `bash make_robot_kit.sh 31 e039 "$PWD" "$PWD/runtime/calibration/pinky_e039.yaml"`을 사용하세요. 사본에서 `bash send_guard.sh <로봇IP>`로 로봇에 패키지를 준비하고, 이후 모든 경로는 그 사본을 기준으로 사용하세요. 기존 임시 폴더가 있으면 먼저 버전을 확인하세요.

## 실행 순서

각 PC 창에서 `K=~/fms_repo_1/g3_drive`를 지정하세요. 별도 사본을 쓰는 경우 실제 사본 경로로 바꾸세요.

1. Pinky에서 모터와 라이다 bringup을 시작하고 PC에서 `bash "$K/connect_pinky.sh" <로봇IP>`를 실행하세요. 새 가드의 `armed=false`와 카메라 전송을 확인하세요.
2. PC의 별도 창에서 `bash "$K/run_localization.sh"`를 실행하고 지도 서버와 AMCL이 활성화되면 다른 창에서 `bash "$K/overlay/show_lanes.sh"`를 실행하세요.
3. 주행 해제 상태로 시작 위치에 놓고 [Z17_RUN.md](Z17_RUN.md)의 2단계부터 진행하세요. 원본 문서의 긴 절대 경로는 위에서 연결한 de7b 경로입니다. 다른 로봇은 전용 사본에서 같은 이름의 파일을 사용하세요.
4. `run_monitor.sh`와 `run_drive_udp.sh`를 따로 실행하세요. `G3 READY | c2.27z17_codex`를 확인하고 주행 해제 상태에서 RViz의 목표와 계획선을 먼저 확인하세요.

기록은 `~/amode_runs`에 저장됩니다. 이전 버전과 주행 기록은 배포 폴더에 포함하지 않습니다.
