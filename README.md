<div align="center">

# AMoDE — 자율주행 로봇택시 관제 시스템

**호출부터 도착까지.** Pinky Pro 로봇택시 군집을 운영하는 Fleet Management System

![Python](https://img.shields.io/badge/Python-3776AB?logo=python&logoColor=white)
![ROS 2](https://img.shields.io/badge/ROS_2-22314E?logo=ros&logoColor=white)
![PyQt6](https://img.shields.io/badge/PyQt6-41CD52?logo=qt&logoColor=white)
![Android](https://img.shields.io/badge/Android-34A853?logo=android&logoColor=white)
![ESP32](https://img.shields.io/badge/ESP32-E7352C?logo=espressif&logoColor=white)

*SeSAC Physical AI 부트캠프 팀 프로젝트 · 2026.11 – 2026.12*

<img src="docs/media/hero_field.jpg" width="720" alt="Pinky Pro 2대 실차 동시 운행">

</div>

---

## 시연

| 실차 — 2대 동시 운행 (12/18) | 시뮬레이션 — 4대 군집 관제 |
| :---: | :---: |
| <img src="docs/media/demo_field.gif" width="360" alt="실차 호출→배차→주행→도착"> | <img src="docs/media/demo_sim.gif" width="360" alt="시뮬레이션 군집 운행"> |
| 호출 → 배차 → 자율주행 → 도착 보고 전 과정 | 교차로 양보·재배치를 포함한 군집 운영 |

| 관제 GUI (AMO Admin) | 고객 앱 |
| :---: | :---: |
| <img src="docs/media/gui_admin.png" width="360" alt="관제 GUI"> | <img src="docs/media/app_user.png" width="200" alt="고객 호출 앱"> |

📺 **전체 시연 영상**: [실차 완주 영상](docs/media/README.md) · [발표 자료](docs/media/README.md)

---

## 프로젝트 소개

AMoDE(Autonomous Mobility-on-Demand)는 **로봇택시 서비스의 전 과정을 축소 구현**한 프로젝트다.
고객이 앱으로 차량을 호출하면, 관제(FMS)가 차량을 배차하고 경로를 계획하며, Pinky Pro 실차가
카메라 기반 자율주행으로 승객을 태우고 목적지까지 운행한다. 신호등(ESP32)·교차로 양보·재배치까지
실제 도시 교통의 축소판을 하나의 시스템으로 묶었다.

**검증 결과** *(모든 수치는 [실차] / [시뮬레이션] 태그로 구분)*

| 항목 | 결과 | 검증 |
| --- | --- | --- |
| 호출→배차→주행→도착 전 과정 완주 | 4건 (12/17 1건 · 12/18 3건) | [실차] |
| 동시 운행 | 2대 (교차로 양보·차간 추종 포함) | [실차] |
| 정차 정밀도 | 목표 대비 0.16 m | [실차] |
| 신호 준수 | 녹색 3회 확인 후 진입 · 빨간불 통과 0회 | [실차] |
| 대기 위치 자동 복귀 | 오차 1.9 cm | [실차] |
| 주행 3구간 연속 도착 | 구간 오차 5.8 / 4.2 / 6.3 cm | [실차] |
| 자동 주차 | 평행 18/18 · 만차 출구 3/3 | [실차] |
| 신호등 인식 | 검출 mAP 93.04% · 점등 판정 99.01% | 비전 검증셋 |
| 4대 군집 운영 · 교차로 구역 정리 | 시나리오 통과 | [시뮬레이션] |
| Cargo 자동 분리 | 공차~700 g 전 조건 성공 | [시뮬레이션] |
| 자동 테스트 | 231개 통과 | [시뮬레이션] |

---

## 시스템 아키텍처

```mermaid
flowchart LR
    APP[고객 앱<br/>Android] -->|호출| WEB[Web Service<br/>HTTP API]
    WEB --> FMS[Main Control FMS<br/>배차·경로·관제]
    GUI[AMO Admin<br/>PyQt6 관제 GUI] --> FMS
    FMS -->|MOVE_TO / STOP| AGENT[차량 에이전트<br/>ROS 2]
    AGENT -->|status 2Hz·도착 보고| FMS
    AGENT --> CAR[Pinky Pro<br/>카메라 자율주행 + AMCL]
    FMS -->|신호 계획 5Hz| SIG[ESP32 신호등 키트]
    CAR -.->|V2 신호 인식| SIG
    FMS --> DB[(Amo DB<br/>운행 기록)]
    VISION[Vision / AI Interface] --> FMS
```

- **관제(FMS)가 두뇌**: 모든 차량의 상태를 모으고, 배차·경로·출발 허가를 결정한다. 차량은 승인 없이는 출발하지 않는다(Motion Gate).
- **차량은 자율, 판단은 분담**: 차선 추종·신호등 인식은 차량이 카메라로 직접, 교차로 충돌 방지·경로는 관제가 전역 정보로 담당한다.
- **계약 우선**: ROS 2 토픽·TCP·HTTP 인터페이스를 [interfaces/](interfaces)에 명세로 두고 각 파트가 독립 개발했다.

---

## 핵심 기능

### 관제 (Main Control / FMS)

| 기능 | 내용 |
| --- | --- |
| **배차 (Dispatch)** | FCFS 큐 + 7단계 자격 검사 + 에너지 모델 → ETA Greedy 선택 · Lookahead 예약 · Idempotent 처리 |
| **경로 계획 (Routing)** | Lanelet 그래프 위 Dijkstra(결정적) · 차로 변경 패널티 · 금지 턴/폐쇄 차로 회피 · Multi-stop · Dynamic Rerouting |
| **Command & Control** | Motion Gate(연결·승인·정지 3조건) · 운영자 명령(409 즉시 거부) · Epoch 만료 · State Watch |
| **Rebalancing** | 유휴 차량 Coverage 최적화(최악 픽업 시간 최소화) · 자리당 1대 · 자동 복귀 |
| **교통 조정** | 신호 주기 마스터(ESP32 연동) · 교차로 Conflict Point 양보 · 차간 추종 |
| **장애 대응** | ack 5 s / link 10 s / stuck 45 s 타이머 · 7단계 보고 검증 · 배터리 미보고 시 전원 제외 |

### 주행 — "지도 = 어디로, 카메라 = 어떻게"

초기의 노드 그래프 주행이 우회전에서 차로를 이탈하는 한계를 겪고, **비전 기반 주행**으로 전환했다.

- **전역 경로**: AMCL로 출발 자세를 잡고 도로 그래프를 탐색해 구간별 단계 목록 생성 (예: 출차 → 커브 → 우회전 → 직진 → 정차)
- **차선 추종**: 차로 중심선 기준 조향 `ω = v(κ + Kθ sinθ − Ke·e)` — 곡률 + 방향 오차 + 좌우 치우침
- **커브**: 차선이 시야를 벗어나면 직전 곡률 + 오도메트리로 보간, 출구에서 차선 재획득
- **정지선·신호**: 다중 프레임 검증 후 감속 정차 → 녹색 3프레임/0.4초 + 경로 확보 확인 후 교차로 진입, 회전은 점선 유도선 추종
- **결과 [실차]**: 주차장 출발 3구간 연속 도착 (D4→마트→학교→시청) — 구간별 오차 **5.8 / 4.2 / 6.3 cm**

### 비전 — 카메라로 도로와 탑승자를 읽는다

| 인식 | 모델 | 성능 |
| --- | --- | --- |
| 신호등 검출 | YOLO11n (학습 12,093장) | mAP50-95 **93.04%** |
| 점등 상태 판정 | OpenCV 밝기 비교 | 정확도 **99.01%** (2,730장 중 2,703) |
| 표지판(제한속도 30/50) | YOLOv8s | 3프레임 연속 확인으로 오표시 제거 |
| 주변 차량 검출 | YOLOv8n | F1 **99.62%** |
| 후미등 상태 | YOLOv8n + OpenCV 추적 | Macro F1 **42.65% → 91.25%** |
| 탑승자 확인 | YuNet + SFace + MediaPipe 삼각측량 | 얼굴 대조 + 깊이 기반 실물 판별 |

차선 인식은 V1(UFLD) → V6(ROS 2 경로 발행)까지 6차례 개선 — 차선이 잠시 끊겨도 최대 0.2초
예측 유지로 **깜빡임 약 80% 감소**(30초 기준 112회 → 31회).

### 주차 — 선은 카메라가, 물체는 라이다가, 확정은 여러 장이

- **칸 인식**: 카메라로 주차선 후보 생성 + 라이다로 찬 칸 제거(높이 125 mm↑, 모양 무관) → 영상 6장이 5 mm 안에 모이면 빈 칸 확정 (후보 흩어짐 4.7 → 1.4 mm)
- **주차 경로·정밀 정지**: 몸체 충돌 검사로 이웃 침범 0 · odom 끝 오차 **≤ 3 mm** · 칸 폭은 측정값 대신 표준 240×130 mm 고정(주차선 침범 0)
- **결과**: [실차] 평행 **18/18** · 직각 17/26 · 만차 출구 3/3 / [시뮬레이션] 평행 45/45 · 직각 54/54

### Cargo — 모터 없는 기계식 결착·분리

별도 액추에이터 없이 **기계적 접촉만으로** 트레일러를 결착·견인·분리한다:
Pinky가 후진하면 정렬 가이드가 Link를 회전시켜 잠금핀이 스프링으로 체결되고(결착),
하차장의 CAM이 Roller를 밀어 올려 핀을 해제한다(분리).

- 3D 프린팅 실물에서 잠금핀 반복 파손 → 실측 물리변수(스프링 k=0.1883 N/mm 등)를 반영한 **PyBullet 물리 시뮬레이션**으로 검증 전환 (Onshape CAD → Trimesh/python-fcl → PyBullet)
- **분리 [시뮬레이션]**: 공차~700 g·편심·고속 조건 모두 자동 분리·정차 성공 (편심 700 g: 핀 상승 14.01 mm, 해제→이탈 0.855 s)
- **결착 한계**: 무오차 진입은 적재량별 4/4 성공, 횡·Yaw 오차 조건은 0/48 — 진입 정렬 보조가 다음 과제

### 서비스·장비

고객 호출 Android 앱 · PyQt6 관제 GUI · PostgreSQL 운행 기록 · ESP32 신호등(micro-ROS)/주차장/충전소 키트.
상세는 아래 [저장소 구성](#저장소-구성)의 각 README 참고.

---

## 트러블슈팅 하이라이트

실차 통합에서 각 파트가 겪은 문제와 해결 과정 전체는 [발표 자료](docs/media/README.md)에 정리했다. 대표 사례:

| 파트 | 문제 | 해결 |
| --- | --- | --- |
| 관제 | 교통 토픽 QoS 불일치(BEST_EFFORT 발행 ↔ RELIABLE 구독)로 구독 무음 실패 | 센서 QoS로 통일 → [실차] 차간 추종 0.16 m |
| 관제 | 운행 중 관제 프로세스 중단 | 두절 감지 → 세대(Epoch) 만료 → 운영자 승인 재개 — 설계된 복구가 그대로 작동 |
| 관제 | 차량 배터리 미보고로 전 차량 배차 제외 | fail-safe 유지한 채 에이전트 고정값 보고로 우회 |
| 비전 | 차선이 잠깐 끊길 때마다 중심선 깜빡임 | 직전 차선 0.2초 예측 유지 — 30초 기준 112회 → 31회 |
| 비전 | 멀리서 꺼진 후미등을 모두 놓침 | 직전 위치·색 추적 결합 — Macro F1 42.65% → 91.25% |
| 비전 | 영상 재전송이 수신을 지연시킴 (p95 723 ms) | 재전송 제거·최신 프레임 우선 — 145 ms, 10 FPS 실차 통합은 UDP 직송 |
| 주차 | 영상 가장자리 띠를 주차선으로 오인해 엉뚱한 칸 진입 | 가장자리 띠를 선 후보에서 제외 — 이후 연속 성공(옆 2 mm·각 1° 안) |
| 주차 | 칸 폭을 짧게 읽어 주차선에 붙음 | 측정값 대신 표준 칸 크기 고정 — 주차선 침범 0 |
| Cargo | 3D 프린팅 잠금핀 반복 파손으로 실물 시험 중단 | 실측 물리변수 기반 PyBullet 시뮬레이션으로 검증 전환 |

---

## 저장소 구성

관제와 관리는 PyQt6 앱 하나로 통합하고, 고객 화면은 Android 앱에서 제공한다.
Main Control과 Web Service는 Python을 사용하며, 실제 차량 구동은 기본적으로 비활성이다.

| 구분 | 구성 요소 | 위치 |
| --- | --- | --- |
| UI | [AMO Admin](UI/MainControllerPC/AMOAdmin/README.md) | `UI/MainControllerPC/AMOAdmin` |
| UI | [고객 앱](UI/UserMobile/AndroidApp/README.md) | `UI/UserMobile/AndroidApp` |
| Service | [Main Control](Service/AMOMainServer/AmoMainControlService/README.md) | `Service/AMOMainServer/AmoMainControlService` |
| Service | [Amo DB](Service/AMOMainServer/AmoDB/README.md) | `Service/AMOMainServer/AmoDB` |
| Service | [Web Service](Service/WebServer/AmoWebService/README.md) | `Service/WebServer/AmoWebService` |
| Service | [AI Interface](Service/AMOAIServer/AMOAIInterface/README.md) | `Service/AMOAIServer/AMOAIInterface` |
| Service | [Vision](Service/AMOAIServer/Vision/README.md) | `Service/AMOAIServer/Vision` |
| Equipment | [Camera Streamer](Equipment/AMOVehicle/AmoControlBoard/CameraStreamer/README.md) | `Equipment/AMOVehicle/AmoControlBoard/CameraStreamer` |
| Equipment | [Driving Controller](Equipment/AMOVehicle/AmoControlBoard/DrivingController/README.md) | `Equipment/AMOVehicle/AmoControlBoard/DrivingController` |
| Equipment | [Depot Controller](Equipment/AMODepot/DepotServer/DepotController/README.md) | `Equipment/AMODepot/DepotServer/DepotController` |
| Equipment | [Parking Controller](Equipment/AMODepot/ParkingStationKit/ParkingControlBoard/ParkingController/README.md) | `Equipment/AMODepot/ParkingStationKit/ParkingControlBoard/ParkingController` |
| Equipment | [Charging Controller](Equipment/AMODepot/ChargingStationKit/ChargingControlBoard/ChargingController/README.md) | `Equipment/AMODepot/ChargingStationKit/ChargingControlBoard/ChargingController` |
| Equipment | [LED Controller](Equipment/SignalKit/SignalController/LEDController/README.md) | `Equipment/SignalKit/SignalController/LEDController` |
| interfaces | [ROS 2 공용 인터페이스](interfaces/amo_msgs/README.md) | `interfaces/amo_msgs` |
| interfaces | [TCP 계약](interfaces/tcp/README.md) | `interfaces/tcp` |
| interfaces | [HTTP 계약](interfaces/http/README.md) | `interfaces/http` |
| maps | [공유 지도](maps/README.md) | `maps` |
| docker | [배포 환경](docker/README.md) | `docker` |
| tests | [통합 검증](tests/integration/README.md) | `tests/integration` |

재구성 전 실행 코드와 당시 문서는 [보존 태그](https://github.com/sesac-robotics/fms_repo_1/tree/archive/pre-reconstruction)에서 확인할 수 있다.

---

## 개발 프로세스

이 저장소는 SW Architecture 도면을 기준으로 구성했다. 검증한 구성 요소를 `dev`에서 통합하고,
팀이 승인한 버전을 `main`에 반영한다.

1. 최신 `dev`에서 개인 작업 브랜치(`feature/*`)를 만든다.
2. 변경한 기능을 로컬에서 테스트하고 작업 브랜치에만 커밋과 푸시를 한다.
3. `dev`를 대상으로 PR을 열고 변경 내용, 테스트 결과와 확인하지 못한 항목을 적는다. 팀원이 코드를 검토하고 필요한 테스트를 직접 실행한 뒤 `dev`에 병합한다.
4. 팀이 통합 결과와 실물 시험 결과를 확인하고 배포를 승인하면 Git 담당자가 `dev` → `main` PR을 병합한다. `main`에 직접 푸시하지 않는다.

기존 브랜치의 코드를 옮길 때는 출처 커밋을 기록하고 검증한 코드와 관련 계약, 테스트만 새 경로로 옮긴다.
[로컬 검사 명령](docs/checks.md) · [개발 및 검증 규칙](AGENTS.md) · [아키텍처와 연동 쟁점](docs/architecture.md) · [브랜치 작업 절차](docs/workflow.md)

---

## 팀 AMoDE

| 이름 | 파트 | 역할 |
| --- | --- | --- |
| 박병준 | 팀장 · 주행 | 프로젝트 총괄 · 차량 주행 제어 |
| 이종서 | 관제 | Main Control(FMS) — 배차 · 경로 계획 · 교통 정리 |
| 이영준 | 관제 | 관제 — 관제 화면 · 운행 관리 |
| 김상원 | 주행 | 차량 주행 제어 — 차선 추종 · 커브/정지선 처리 |
| 장현우 | 비전 | 차선·정지선 · 신호등·표지판 인식 |
| 김민지 | 비전 | 주변 차량 · 탑승자 확인 |
| 성재민 | 주차 | 주차 칸 탐색 · 진입 경로 · 자동 주차 |
| 윤중호 | Cargo | 화물 결착·분리 기구 설계 · 물리 시뮬레이션 |
