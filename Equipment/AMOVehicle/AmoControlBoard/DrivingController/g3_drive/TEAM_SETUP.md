# Pinky G3 팀원 실행 안내 · c2.27z26_signal

`dev`의 실행 폴더는 [g3_drive](README.md)입니다. 12월 17일 z26의 주행기, 가드, 지도, RViz 설정과 12월 18일 관제 연동 코드를 함께 사용합니다. 이전 버전에서 켜 둔 가드와 주행기는 주행 해제와 바퀴 정지를 확인한 뒤 종료하세요. 두 프로세스 모두 z26으로 다시 시작해야 합니다.

> **사람과 다른 로봇이 없는 통제된 모형 트랙 전용입니다.** 기본 설정에서 전방 장애물 자동 정지가 꺼져 있습니다. 라이다 상태 검사는 계속 동작합니다. 전원을 즉시 차단할 수 있게 준비하세요. 동일 네트워크에서 다른 로봇이 같은 ROS 도메인을 사용하면 구동을 허용하지 마세요.

## 처음 받는 PC

Ubuntu 24.04, ROS 2 Jazzy, Fast DDS, Nav2, RViz2, tmux, Docker, Python 3.12와 NumPy, SciPy, Pillow, PyYAML, OpenCV가 필요합니다. 비전 패키지와 메시지가 설치된 Docker 이미지 `amode-lane-v4:jazzy-cpu`는 별도로 준비하세요. 이미지를 다른 이름으로 갖고 있다면 `AMODE_VISION_IMAGE`에 태그를 지정하세요.

아래는 새 PC에서 원본 스크립트가 찾는 경로를 연결하는 예입니다. `~/fms_repo_1`에 기존 작업이 있으면 그대로 두고 별도 경로에서 클론하세요. 주행기와 사전 검사는 이 키트의 `runtime/basic_drive` 및 `runtime/turns_patch`를 사용합니다. `AMODE_TEAM`이나 `AMODE_TURNS`로 다른 경로를 지정하면 해당 폴더의 파일이 키트의 해시와 일치해야 합니다.

```bash
git clone --single-branch --branch dev https://github.com/sesac-robotics/fms_repo_1.git ~/fms_repo_1
cd ~/fms_repo_1/Equipment/AMOVehicle/AmoControlBoard/DrivingController/g3_drive
```

## 기존 설치 이전

기존 최상위 `g3_drive`는 `Equipment/AMOVehicle/AmoControlBoard/DrivingController/g3_drive`로 이동했습니다. 먼저 실행 중인 주행기와 가드를 종료하고 새 경로에서 작업하세요.

1. `K`와 터미널 바로가기를 새 폴더로 바꾸세요. Git에서 제외한 V2 가중치와 기존 로봇별 사본은 자동으로 이동하지 않습니다. 아래 모델 설치 및 해시 검사를 새 폴더에서 진행하세요.
2. 이전 안내로 만든 `~/amode_pc`, `~/calib`, `~/Documents/ChatGPT/amode/deliverables` 아래의 심볼릭 링크를 확인하세요. 아래 설정 명령은 이전 키트를 가리키는 끊어진 링크만 새 경로로 연결합니다. 별도 설치 파일과 정상 링크는 유지합니다.
3. e039는 새 키트에서 전용 사본을 다시 생성하세요. 기존 사본과 새 사본의 가드·주행기를 섞어 실행하지 마세요.

## 신호등 모델과 PC 환경

이미 설치한 팀원도 기존 주행기와 가드를 종료한 뒤 새로 받은 `g3_drive` 안에서 실행하세요. 같은 모델이 있으면 해시만 확인합니다. 다른 파일이 있으면 덮어쓰지 않습니다.

```bash
(
  set -eu
  model=signal_v2/assets/v2-best-epoch-010.pt
  expected=dc87376d773495a08f9607009ba5a84ef157e5a54e81cb6d3d932f229ec76949
  if [[ ! -e "$model" && ! -L "$model" ]]; then
    tmp=$(mktemp "signal_v2/assets/v2.XXXXXXXX.part")
    trap 'rm -f -- "$tmp"' EXIT
    curl -fL --retry 2 -o "$tmp" https://github.com/sesac-robotics/fms_repo_1/releases/download/pinky-ai-interface-udp-v1.0.0/v2-best-epoch-010.pt
    printf '%s  %s\n' "$expected" "$tmp" | sha256sum -c -
    mv -n -- "$tmp" "$model"
  fi
  printf '%s  %s\n' "$expected" "$model" | sha256sum -c -
)
```

[팀 릴리스](https://github.com/sesac-robotics/fms_repo_1/releases/tag/pinky-ai-interface-udp-v1.0.0)의 모델과 실행 당시 가중치의 SHA-256은 같습니다. 검사에 실패하면 파일을 확인한 뒤 진행하세요.

신호등 인식에는 PC의 `~/Documents/yolo11/bin/python`을 사용합니다. 새 PC에서는 아래 명령으로 별도 환경을 만들 수 있습니다. 기존 환경을 사용한다면 건너뛰세요.

```bash
python3.12 -m venv ~/Documents/yolo11
~/Documents/yolo11/bin/python -m pip install -r signal_v2/requirements.txt
```

아래 블록은 PC의 누락된 경로만 연결하고 배포 파일과 주행 의존성을 검사합니다. ROS 노드나 모터를 시작하지 않습니다. 다른 설치가 섞이지 않도록 출력된 경로를 확인하세요.

```bash
(
  set -e
  K=$(pwd -P)
  test -f "$K/signal_v2/worker.py"
  sha256sum --quiet -c Z26_SOURCE.sha256
  B="$HOME/amode_pc/pinky_home/baseline_e086_20261208"
  D="$HOME/Documents/ChatGPT/amode/deliverables"
  mkdir -p "$B" "$D" "$HOME/calib"
  link_missing() {
    local old="$HOME/fms_repo_1/g3_drive${1#"$K"}"
    if [[ -L "$2" && ! -e "$2" && "$(readlink -- "$2")" == "$old" ]]; then
      ln -sfnT -- "$1" "$2"
      printf '이전 키트 링크 갱신  %s\n' "$2"
    elif [[ -e "$2" || -L "$2" ]]; then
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
  link_missing "$K" "$D/g3_goal_20261215_c227z26_signal"
  bash "$K/check.sh"
)
```

## 로봇별 준비

- **de7b**는 기본 도메인 30과 `~/calib/pinky_de7b.yaml`을 사용합니다. Pinky의 `~/amode_basic_drive/amode_drive`에는 [기본 주행 패키지](runtime/basic_drive/amode_drive/)가 필요합니다. 가드와 카메라는 노트북의 `connect_pinky.sh`에서 함께 시작합니다.
- **e039**는 카메라 회전, 해상도, 장착 위치가 보정 조건과 일치할 때 아래 명령으로 같은 상위 폴더에 `g3_drive_e039` 사본을 만드세요. 원본 `g3_drive`에서 모델 설치와 해시 검사를 먼저 마치세요.

```bash
cd ~/fms_repo_1/Equipment/AMOVehicle/AmoControlBoard/DrivingController/g3_drive
bash make_robot_kit.sh 31 e039
```

### 12월 18일 관제 연동 설정

| 차량 | 실행 폴더 | ROS 도메인 | 카메라 UDP | 관제 주행 컨테이너 | 보정 파일 |
|---|---|---|---|---|---|
| de7b | `g3_drive` | 30 | 47000 | `amode-drive-30` | `pinky_de7b.yaml` |
| e039 | `g3_drive_e039` | 31 | 47001 | `amode-drive-31` | `pinky_e039.yaml` |

e039는 새 사본에서 `bash send_guard.sh <로봇IP>`로 가드를 준비하세요. 기존 사본과 로봇의 임시 폴더는 자동으로 갱신되지 않습니다. 기존 사본을 쓰고 있다면 별도 경로에 새 사본을 만들고 로봇 쪽 버전도 확인하세요. 가드와 PC 수신기는 반드시 같은 사본을 사용하세요.

관제에서 명령을 받을 때는 아래 실행 순서의 주행기 단계에서 `bash "$K/run_drive_fms.sh"`를 사용하세요. 실행 창에 이전 차량의 `AMODE_DOMAIN`, `AMODE_CALIB`, `AMODE_PC_ENV`가 남아 있으면 사본의 기본값보다 우선합니다. 실행 전 해당 값을 확인하세요. 다른 보정 파일을 쓰려면 키트 생성 시 네 번째 인수로 지정하세요.

## 실행 순서

각 PC 창에서 `K=~/fms_repo_1/Equipment/AMOVehicle/AmoControlBoard/DrivingController/g3_drive`를 지정하세요. 별도 사본을 쓰는 경우 실제 사본 경로로 바꾸세요.

1. Pinky에서 모터와 라이다 bringup을 시작하고 PC에서 `bash "$K/connect_pinky.sh" <로봇IP>`를 실행하세요. 새 가드의 `armed=false`와 카메라 전송을 확인하세요.
2. PC의 별도 창에서 `bash "$K/run_localization.sh"`를 실행하고 지도 서버와 AMCL이 활성화되면 다른 창에서 `bash "$K/overlay/show_lanes.sh"`를 실행하세요.
3. [z26 실행 안내](README.md)의 2단계부터 모니터, 초기 위치 추정, 주행기 순서로 진행하세요. `V2 BOX REC`와 `G3 READY | c2.27z26_signal`을 확인하세요. 다른 로봇용 사본은 모든 창에서 해당 사본의 경로를 사용하세요.
4. [통신 진단과 rosbag](README.md)은 선택 사항입니다. 원본 진단기는 ROS 도메인 30을 사용합니다. 다른 도메인용 사본에는 별도 확인이 필요합니다.

[경로표](z20_routes_20261217.csv)는 계획 가능한 경로를 보여 줍니다. Z18과 Z20 문서는 과거 기록입니다. 주행 영상, 진단 로그, rosbag은 각 PC의 `~/amode_runs`에 보관합니다.
