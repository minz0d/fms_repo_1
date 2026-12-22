# Driving Controller · Pinky Pro 실차 주행

**최종 주행 코드는 [g3_drive](g3_drive/)의 `c2.27z26_signal`과 관제 연동 모듈입니다.** 차량은 관제 또는 RViz에서 목표를 받고, 카메라로 차선과 교차로 유도선을 추적합니다. 바퀴 오도메트리로 이동 거리와 회전량을 계산하고 주행 상태를 관제에 보고합니다.

[설치와 차량별 설정](g3_drive/TEAM_SETUP.md) · [단독 주행과 신호 판정](g3_drive/README.md) · [트랙 도면과 실측 지도](g3_drive/overlay/README.md) · [관제 연동 기록](https://k8c1.atlassian.net/wiki/spaces/K8C1sesac/pages/39649283)

## 실행 모드 선택

| 목적 | PC 실행 파일 | 목표와 주행 상태 |
| --- | --- | --- |
| 관제 배차 | [run_drive_fms.sh](g3_drive/run_drive_fms.sh) | 차량 에이전트가 `/amode/mission`으로 시작·정지·재개·취소를 전달합니다. 주행기는 `/amode/drive_status`로 진행 상태와 도착을 보고합니다. |
| 단독 주행 | [run_drive_udp.sh](g3_drive/run_drive_udp.sh) | RViz의 **2D Goal Pose** 또는 [station.sh](g3_drive/station.sh)로 목표를 지정합니다. RViz에서 계획 경로를 확인할 수 있습니다. |
| 주행 기록 | [run_monitor.sh](g3_drive/run_monitor.sh) | 주행기와 별도 창에서 실행합니다. 주행별 영상과 JSONL 로그를 `~/amode_runs`에 저장합니다. |

한 차량에는 주행기 하나만 실행합니다. [팀 설치 안내](g3_drive/TEAM_SETUP.md)에서 V2 신호등 모델과 차량별 보정 파일을 준비한 뒤 가드, 위치 추정, 모니터, 주행기 순서로 시작합니다.

> **실차 운용 범위** · z26 기본 설정에서는 전방 장애물 자동 정지가 꺼져 있습니다. 통제된 모형 트랙에서만 사용하세요. 관제에서 받은 다른 차량의 위치를 이용하는 차간 거리 제어는 보행자나 임의의 장애물을 감지하지 않습니다.

## 주행 제어 흐름

```mermaid
flowchart LR
    FMS["관제 임무"] --> Plan["경로와 주행 구간 결정"]
    Goal["RViz 목표"] --> Plan
    Plan --> Control["구간별 속도와 조향"]
    Camera["카메라"] --> Vision["차선 · 유도선 · 신호등"]
    Vision --> Control
    Odom["바퀴 오도메트리"] --> Control
    Control --> Guard["Pinky 가드"]
    Guard --> Wheels["모터 구동"]
```

| 단계 | 주요 코드 | 역할 |
| --- | --- | --- |
| 출발 위치와 경로 | [relocalize.py](g3_drive/relocalize.py) · [g3_plan.py](g3_drive/g3_plan.py) | 정지 스캔과 실측 지도로 출발 자세를 확인하고 도로 그래프에서 주행 구간을 나눕니다. |
| 차선·회전 | [g3_control.py](g3_drive/g3_control.py) · [g3_lk.py](g3_drive/g3_lk.py) · [amode_live_turns.py](g3_drive/amode_live_turns.py) | 차선과 도로 경계, 교차로 유도선을 관측하고 오도메트리로 프레임 사이의 이동을 반영합니다. |
| 신호등 | [signal_v2](g3_drive/signal_v2/) · [north_left_z26.py](g3_drive/north_left_z26.py) | 진입 방향별 신호등을 선택합니다. 정지선에서 적색·황색·소등·미확인은 대기하고 최근 0.4초 안에 녹색이 연속 3프레임 확인되면 진입 조건을 다시 평가합니다. |
| 관제 연동 | [fms_link.py](g3_drive/fms_link.py) · [fms_traffic.py](g3_drive/fms_traffic.py) | 임무 상태를 관리하고 `/amode/traffic`으로 받은 같은 차로의 앞차 정보를 속도 제어에 사용합니다. |

## 실차 검증 기록

| 일자 | 차량과 경로 | 관측 결과 |
| --- | --- | --- |
| [2026-12-17](https://k8c1.atlassian.net/wiki/spaces/K8C1sesac/pages/39485442) | D4 → S4 | 도착 시 오도메트리와 계획 목표의 평면거리 5.8 cm, 정차 표식 기준 종방향 오차 +1.1 cm |
| [2026-12-18](https://k8c1.atlassian.net/wiki/spaces/K8C1sesac/pages/38993928) | PINKY-01 · e039 · ROS 31 · UDP 47001 | 동시 운행 중 차고 출차 → S4 승차 → S8 하차 → 자동 귀가 완료 |
| [2026-12-18](https://k8c1.atlassian.net/wiki/spaces/K8C1sesac/pages/39649283) | PINKY-02 · de7b · ROS 30 · UDP 47000 | 같은 관제에서 S5 승차 → S4 하차 완료 |

별도 e039 D4 → S5 재시험에서는 오도메트리 지연이 반복된 후 ARM 해제로 종료됐습니다. [동시 운행 영상](https://k8c1.atlassian.net/wiki/spaces/K8C1sesac/pages/37814277)과 [재시험 기록](https://k8c1.atlassian.net/wiki/spaces/K8C1sesac/pages/39649283)에서 각 운행 결과를 확인할 수 있습니다.

## 로봇 없이 확인하기

저장소 루트에서 Python 3.12와 pytest를 사용합니다. 아래 명령은 ROS 노드나 모터를 시작하지 않습니다.

```bash
cd Equipment/AMOVehicle/AmoControlBoard/DrivingController/g3_drive
sha256sum --quiet -c Z26_SOURCE.sha256
PYTHONPATH=.:runtime/basic_drive:maps python3 -B -m pytest -q test_*.py
```

모델 설치 후에는 같은 폴더에서 `bash check.sh`로 모델·지도·실행 의존성과 구문을 확인합니다. 이전 최상위 `g3_drive`를 쓰던 PC는 [경로 이전 안내](g3_drive/TEAM_SETUP.md#기존-설치-이전)를 먼저 확인하세요.

## 함께 있는 구성 요소

- [basic_drive](basic_drive/)는 기본 주행 기능과 시뮬레이션을 다룹니다. z26 실행에 필요한 버전은 [g3_drive/runtime/basic_drive](g3_drive/runtime/basic_drive/)에 포함돼 있습니다.
- [parking](parking/)은 빈 주차칸 탐색과 평행·직각 주차를 담당합니다.
- [tail_lights](tail_lights/)는 주행 상태를 후미등 신호로 변환합니다.
