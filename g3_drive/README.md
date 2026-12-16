# Pinky G3 비전 주행 · c2.27y

RViz의 **2D Goal Pose**로 목적지를 받으면 G3 도로 그래프에서 차선 변경, 커브, 교차로 등 주행 순서를 정합니다. 각 구간에서는 카메라로 관측한 차선·유도선과 오도메트리를 이용해 조향합니다. RViz에 표시하는 계획선은 경로 확인용입니다.

> **모형 트랙 시험용입니다.** 이 버전은 전방 라이다 장애물 자동 정지가 기본적으로 꺼져 있습니다. 가드는 구동이 해제된 상태로 시작합니다. 위치 추정과 스캔 수신 상태 확인에는 여전히 라이다가 필요합니다. 사람이나 다른 차량과 공간을 공유하는 환경에서 사용하지 마세요.

## 파일 위치

| 용도 | 관련 파일 |
|---|---|
| 최초 경로 계획과 경로 구간 전환 | [g3_plan.py](g3_plan.py), [g3_control.py](g3_control.py), [brain_node.py](brain_node.py) |
| 차선 유지·차선 변경 | [g3_lk.py](g3_lk.py), [amode_lane_change.py](amode_lane_change.py), [lc2_vision.py](lc2_vision.py) |
| 교차로와 진출입 | [amode_live_turns.py](amode_live_turns.py), [회전 보조 모듈](runtime/turns_patch/) |
| 도로 그래프·실측 지도·RViz | [maps/amode_map](maps/amode_map/), [overlay](overlay/) |
| 공통 주행 패키지·AMCL·초기 위치 추정 | [runtime](runtime/) |
| 카메라 수신·로그 기록 | [camera_receiver.py](camera_receiver.py), [g3_monitor.py](g3_monitor.py) |

## 내려받기와 정적 확인

저장소를 처음 받는 경우 다음과 같이 확인합니다. 아래 명령은 ROS 노드나 모터를 시작하지 않습니다.

```bash
git clone --single-branch --branch final_driving https://github.com/sesac-robotics/fms_repo_1.git fms-final-driving
cd fms-final-driving/g3_drive
bash check.sh
```

주행 모듈과 지도 파일은 2026년 12월 16일의 `g3_goal_20261215_c227y`에서 가져왔습니다. 기존 장비의 절대 경로를 사용하던 PC 스크립트가 이 폴더의 `runtime/`을 읽도록 정리했습니다. 원본 주행 판단 코드와 지도값은 그대로입니다.

- `runtime/basic_drive/`는 팀의 [기본 주행 소스 af44c69](https://github.com/sesac-robotics/fms_repo_1/commit/af44c697f5128d39118037dc36ea14b4e93328cf)에서 가져온 실행 모듈입니다. 카메라 송신기 주석의 IP 예시는 일반화했습니다.
- `team.sha256`과 `r6b.sha256`은 원본에서 지정한 기본 주행 6개 파일과 회전 보조 7개 파일의 일치 여부를 검사합니다. `check.sh`는 지도와 파일 구성, Python·Bash 구문도 검사합니다.
- `runtime/amcl.yaml`은 현장 Nav2 설정에서 초기 위치 추정에 사용하는 AMCL 항목만 추출했습니다. 스캔 정합 출처는 [SOURCE.txt](runtime/auto_localization/match_core/SOURCE.txt)에 있습니다.

## 장비별 준비 사항

| 환경 | 필요한 항목 |
|---|---|
| PC | Ubuntu 24.04, Python 3.12, ROS 2 Jazzy, Fast DDS, Nav2의 AMCL·맵 서버·라이프사이클 관리자, RViz2, tmux, Docker, NumPy, SciPy, Pillow, PyYAML, OpenCV |
| 비전 컨테이너 | `amode_vision_v6`와 `amode_vision_msgs`가 설치된 이미지. 기본 태그는 `amode-lane-v4:jazzy-cpu`이며 `AMODE_VISION_IMAGE`로 지정할 수 있습니다. |
| 카메라 | `AMODE_CALIB`에 해당 로봇의 640×480 카메라 보정 YAML 절대 경로를 설정합니다. 보정값과 Docker 이미지는 별도로 준비합니다. |
| Pinky | ROS 2 Jazzy, 카메라와 `rpicam-vid`, 모터·라이다 bringup이 필요합니다. 원격 가드가 읽는 `~/amode_basic_drive/amode_drive/`는 이 폴더의 `runtime/basic_drive/amode_drive/`와 버전을 맞춥니다. |
| 통신 | PC와 로봇 모두 ROS 도메인 30을 사용합니다. PC에 추가 ROS 작업공간이 필요하면 `AMODE_ROS_SETUP`으로 해당 `setup.bash`의 경로를 지정합니다. |

### 실행 파일의 역할

- `run_localization.sh`는 실측 지도와 AMCL을 시작합니다. `overlay/show_lanes.sh`는 도면을 RViz에서 표시합니다.
- `run_relocalize.sh`는 정지 상태에서 초기 위치를 추정합니다. 대칭 구간은 `run_relocalize_hint.sh`에서 방향과 위치 힌트를 사용할 수 있습니다.
- `connect_pinky.sh`와 `pinky_guard.sh`는 로봇의 카메라 송신과 구동 가드를 관리합니다.
- `run_drive_udp.sh`는 실행 전 검사를 거쳐 통합 주행기를 시작합니다. `run_monitor.sh`는 주행이 시작되면 PC의 `~/amode_runs/`에 JSONL과 MP4를 기록합니다. `run_goal.sh`는 모니터의 호환용 이름입니다.

## 현장 기록과 확인 범위

2026년 12월 16일 오전 로그의 도착 오차는 오도메트리 기준입니다. 로그에 실행 폴더명이 없어 아래 두 도착 기록의 정확한 빌드는 확인되지 않았습니다.

| 경로 | 오전 기록 |
|---|---|
| ① 차선 변경 → 좌상단 커브 → 상단 직진 | 09시 49분 도착, 4.2 cm |
| ② 교차로 직진 → 외곽 합류 → 좌상단 커브 | 오전 미시험 |
| ③ 차선 변경 → 커브 → 교차로 진입 → 좌회전 | 10시 31분 도착, 5.0 cm |

이 브랜치에 묶은 파일로 실차 주행은 재검증하지 않았습니다. 영상, 개인 설정과 현장 로그는 포함하지 않습니다.

### 원본 설정에서 유의할 점

- `run_drive_udp.sh`에 `AMODE_G3_BLIND`가 두 번 등장합니다. 차선 유지기는 거리로, 교차로 제어기는 기능 활성 여부로 해석합니다. 원본 동작을 보존하기 위해 이 설정은 변경하지 않았습니다.
- `AMODE_GUIDE_HALF_W`는 원본 UDP 실행 스크립트에서 컨테이너로 전달하지 않습니다. 교차로 유도선 기준 반폭 기본값은 0.0875 m입니다.
