<div align="center">

# 🚕 AMoDE
### 택시와 렌터카의 경계를 없앤 호출형 자율주행 모빌리티 서비스

**Autonomous Mobility-on-Demand Everywhere**

**Physical AI 로보틱스 실전랩 부트캠프** · 자율주행 시스템 통합 프로젝트 1팀 (8인) · 2026.11 – 2026.12

![Python](https://img.shields.io/badge/Python-3776AB?logo=python&logoColor=white) ![ROS 2](https://img.shields.io/badge/ROS_2_Jazzy-22314E?logo=ros&logoColor=white) ![YOLO](https://img.shields.io/badge/Ultralytics_YOLO-111F68?logo=yolo&logoColor=white) ![OpenCV](https://img.shields.io/badge/OpenCV-5C3EE8?logo=opencv&logoColor=white) ![ONNX](https://img.shields.io/badge/ONNX_Runtime-005CED?logo=onnx&logoColor=white) ![FastAPI](https://img.shields.io/badge/FastAPI-009688?logo=fastapi&logoColor=white) ![PostgreSQL](https://img.shields.io/badge/PostgreSQL-4169E1?logo=postgresql&logoColor=white) ![PyQt6](https://img.shields.io/badge/PyQt6-41CD52?logo=qt&logoColor=white) ![Docker](https://img.shields.io/badge/Docker-2496ED?logo=docker&logoColor=white) ![ESP32](https://img.shields.io/badge/ESP32-E7352C?logo=espressif&logoColor=white)

<sub>차량을 호출하면 관제 서버가 배차하고, 소형 로봇 Pinky Pro가 카메라로 차선과 신호를 읽으며 목적지까지 스스로 주행합니다</sub>

<img src="docs/images/s1-dispatch.gif" width="720" alt="모형 도로에서 Pinky Pro 차량이 주행하는 시연">

<sub>S1. 호출 · 배차 · 출발 — 배차받은 차량이 모형 도로를 주행하는 모습 (배속)</sub>

</div>

---

## 한눈에 보기

| | |
|---|---|
| **문제** | 자율주행 차량 여러 대를 함께 운용하려면 효율적인 배차, 경로 충돌 방지, 교통법규 준수를 동시에 해결해야 함 |
| **해결** | 관제는 배차·경로·교통 정리를 맡고, 각 차량은 카메라로 도로를 보며 독립적으로 주행하는 구조로 분리 |
| **서비스** | Taxi(호출 이동) · Rent(이용 후 자동 주차·반납) · Cargo(화물 트레일러 견인) |
| **구성** | 관제 서버 + AI 서버 + 주행 노트북 + Pinky Pro + ESP32 신호등 3대 |

| 실차 호출 완주 | 실차 동시 운행 | 신호등 검출 | 점등 상태 판정 | 앞차 검출 | 실차 평행 주차 |
|:---:|:---:|:---:|:---:|:---:|:---:|
| **4건** | **2대** | **93.04%** | **99.01%** | **99.62%** | **18 / 18** |
| 호출→배차→승차→하차 | 단일 관제 | mAP50-95 | 2,730장 중 2,703장 | F1 · 시험 130장 | 성공 / 시도 |

---

## 시연

손님 한 명의 이동 순서를 따라 구성한 시나리오입니다. S1은 맨 위 영상입니다.

<div align="center">

| S2. 차선 주행 | S3. 신호 교차로 |
|:---:|:---:|
| <img src="docs/images/s2-lane.gif" width="400" alt="S2 차선 주행"> | <img src="docs/images/s3-signal.gif" width="400" alt="S3 신호 교차로 좌회전"> |
| 직선과 급커브를 차로 가운데로 주행 | 정지선에서 대기하다가 초록불에 좌회전 |
| **S4. 어린이 보호구역** | **S5. 차선 변경** |
| <img src="docs/images/s4-schoolzone.gif" width="400" alt="S4 어린이 보호구역 감속"> | <img src="docs/images/s5-lanechange.gif" width="300" alt="S5 차선 변경"> |
| 붉은 노면과 표지판을 인식해 제한속도 50 → 30 전환 | 점선 확인 → 옆 차로가 비면 S자로 이동 → 새 차로 정렬 |
| **S7. 자동 주차** | **S8. 관제 (4대 시뮬레이션)** |
| <img src="docs/images/s7-parking-parallel.gif" width="400" alt="S7 평행 주차"> | <img src="docs/images/s8-fleet-sim.gif" width="400" alt="4대 군집 관제 시뮬레이션"> |
| 빈 칸을 스스로 찾아 주차 | 신호와 교차로 진입 순서를 정리하며 4대 운영 |

</div>

<div align="center">
<sub>긴 영상은 배속으로 줄였습니다. 원본: <a href="docs/videos/s1-dispatch.mp4">S1 전체 (MP4, 45초)</a> · <a href="docs/videos/cargo-coupling.mp4">Cargo 결착 (MP4)</a> · <a href="docs/videos/cargo-release.mp4">Cargo 분리 (MP4)</a></sub>
</div>

---

## 시스템 구조

<img src="docs/images/sw-architecture.png" width="820" alt="SW 구성도">

| 구성 | 역할 | 기술 |
|:---|:---|:---|
| **Main Control** | 배차, 경로 계획, 교차로·합류 정리, 이상 상황 처리 | FastAPI · PostgreSQL · ROS 2 |
| **AI Interface · Vision** | 카메라 영상 수신, 비전 모델 3개 호출, 결과 취합·전달 | UDP · HTTP · YOLO · OpenCV · Docker |
| **주행 제어기** | 차선 추종, 정지선·신호 대응, 교차로 회전, 차선 변경 | ROS 2 · AMCL · 오도메트리 |
| **관제 화면** | 실시간 지도, 차량 상태, 운영자 명령 | PyQt6 · TCP |
| **신호등** | 교차로 신호 3대 제어, 관제와 연동 | ESP32 · micro-ROS |

<details><summary><strong>통신 구조 · HW 구성 · 시연 지도</strong> — 클릭하여 펼치기</summary>

<br>

**통신 구조**

<img src="docs/images/communication.png" width="820" alt="통신 구조">

**HW 구성**

<img src="docs/images/hw-architecture.png" width="820" alt="HW 구성">

**시연 지도** — 한 차로 폭 195 mm (Pinky 폭 110~120 mm), T자 교차로에 신호등 3대

<img src="docs/images/track-map.png" width="560" alt="시연 시나리오 지도">

</details>

---

## 1. 비전 — 카메라로 도로를 읽는다

<img src="docs/images/vision-architecture.png" width="820" alt="비전 시스템 구조">

AI Interface가 Pinky의 640×480 영상을 UDP로 받아 비전 서비스 3개에 같은 사진을 병렬로 보냅니다. 결과는 `robot_id`와 `frame_id`로 묶어 주행 노트북에 HTTP로 전달합니다.

| 차선 인식 | 정지선 인식 |
|:---:|:---:|
| <img src="docs/images/vision-lane.gif" width="400" alt="차선 인식"> | <img src="docs/images/vision-stopline.gif" width="400" alt="정지선 인식"> |
| 좌우 차선을 추적해 차로 중심선과 조향 경로 계산 | OpenCV로 정지선을 찾아 남은 거리 추정 |
| **신호등 인식** | **제한속도 표지판 인식** |
| <img src="docs/images/vision-traffic-light.gif" width="400" alt="신호등 인식"> | <img src="docs/images/vision-sign.gif" width="400" alt="표지판 인식"> |
| YOLO11n으로 검출하고 램프 밝기를 비교해 색 판정 | YOLOv8s로 30·50 구분, 3프레임 연속일 때만 표시 |
| **주변 차량 · 후미등 인식** | **비상 차량 · 장애물 인식** |
| <img src="docs/images/vision-vehicle.gif" width="400" alt="차량과 후미등 인식"> | <img src="docs/images/vision-hazard.gif" width="400" alt="비상 점멸과 장애물 인식"> |
| 차체를 검출하고 후미등의 적색·소등·좌우 황색 판정 | 앞차의 비상 점멸과 장애물이 놓인 차로 확인 |

**탑승자 확인**은 YuNet·SFace로 등록한 얼굴인지 비교하고, 두 카메라의 얼굴 특징점을 삼각측량해 사진이 아닌 실제 얼굴인지 판별합니다.

| 항목 | 결과 | 평가 기준 |
|---|---:|---|
| 신호등 검출 mAP50-95 | **93.04%** | 검증 이미지 1,233장 (학습 12,093장) |
| 점등 상태 판정 정확도 | **99.01%** | 신호등 크롭 2,730장 중 2,703장 |
| 주변 차량 검출 F1 | **99.62%** | 시험 이미지 130장 |
| 후미등 상태 Macro F1 | 42.65% → **91.25%** | 추적 개선 후 기존 시험 48장 재평가 |
| 중심선 깜빡임 | 112회 → **31회** | 같은 30초 영상, 최대 0.2초 예측 유지 |

---

## 2. 관제 — 모든 판단은 Main Control 한 곳에서

- **배차** — 선착순 큐에서 7단계 자격 검사를 통과한 차량 중 도착 예상 시간이 가장 짧은 차량 선택
- **경로 계획** — 차로 단위 Lanelet 그래프에서 Dijkstra로 탐색하고, 경로가 막히면 다시 계산
- **출발 허가** — 연결됨 · 승인 대기 없음 · 정지 아님을 모두 만족해야 출발 (Motion Gate)
- **재배치** — 빈 차를 대기 자리에 한 대씩 분산해 가장 먼 픽업 시간을 최소화
- **이상 처리** — 명령 응답 없음 5초, 상태 보고 없음 10초, 운행 중 정지 45초를 기준으로 재배차·연결 끊김·운영자 알림 처리

| 항목 | 결과 | 검증 |
|---|---:|:---:|
| 호출 → 배차 → 승차 → 하차 완주 | **4건** | 실차 |
| 단일 관제 동시 운행 | **2대** | 실차 |
| 앞차 뒤 자동 정지 후 재출발 | **0.16 m** | 실차 |
| 4대 군집 운영 | 시나리오 통과 | 시뮬레이션 |
| 자동 테스트 | **231개** 통과 | 시뮬레이션 |

---

## 3. 주행 — 지도는 어디로, 카메라는 어떻게

처음에는 노드 그래프를 따라 달렸지만 우회전에서 차로를 벗어났습니다. 그래서 지도는 갈 길만 정하고, 실제 조향은 카메라로 본 차선을 따르도록 바꿨습니다.

- **차선 추종** — 곡률, 방향 오차, 좌우 치우침으로 조향 계산: `ω = v(κ + Kθ·sinθ − Ke·e)`
- **커브** — 차선이 시야에서 사라지면 직전 곡선과 바퀴 이동량으로 이어 가고, 출구에서 다시 찾은 차선으로 갱신
- **신호 교차로** — 정지선에 멈춘 뒤 녹색 3프레임·0.4초와 경로 확보를 확인하고 진입
- **실차 결과** — 주차장에서 출발해 세 구간 연속 도착, 구간별 오차 **5.8 · 4.2 · 6.3 cm**

---

## 4. 주차 — 선은 카메라가, 물체는 라이다가

| 평행 주차 | 직각 주차 |
|:---:|:---:|
| <img src="docs/images/s7-parking-parallel.gif" width="400" alt="평행 주차"> | <img src="docs/images/s7-parking-perpendicular.gif" width="400" alt="직각 주차"> |

카메라로 주차선 후보를 만들고 라이다로 찬 칸을 제외합니다. 영상 6장이 5 mm 안에서 일치하면 빈 칸으로 확정하고, 충돌 검사를 거친 경로로 들어갑니다.

| 구분 | 실차 (성공 / 시도) | 시뮬레이션 |
|---|:---:|:---:|
| 평행 주차 | **18 / 18** | 45 / 45 |
| 직각 주차 | **17 / 26** | 54 / 54 |
| 만차 시 출구 이동 | **3 / 3** | — |

---

## 5. Cargo — 모터 없는 결착과 분리

| 자동 결착 | 자동 분리 |
|:---:|:---:|
| <img src="docs/images/cargo-coupling.gif" width="400" alt="Cargo 자동 결착"> | <img src="docs/images/cargo-release.gif" width="400" alt="Cargo 자동 분리"> |
| 후진하면 가이드가 정렬하고 스프링 핀이 잠김 | 하차장의 CAM이 핀을 들어 올려 트레일러 분리 |

<img src="docs/images/cargo-structure.png" width="820" alt="Cargo 구조">

3D 프린팅 잠금핀이 반복해서 파손되어, 실측한 스프링·탄성가이드 값을 넣은 PyBullet 시뮬레이션으로 검증을 이어 갔습니다. 분리는 공차~700 g의 시험 조건에서 모두 성공했습니다. 결착은 오차가 없을 때 4/4 성공했지만, 진입 위치나 각도가 어긋난 조건에서는 0/48로 실패해 개선 과제로 남았습니다.

---

## 문제 해결

| 파트 | 문제 | 해결 | 결과 |
|---|---|---|---|
| 비전 | 빠진 사진을 재전송하자 수신이 지연됨 | 재전송을 없애고 최신 사진 우선 처리 | p95 수신 지연 **723 → 145 ms** |
| 비전 | 실물과 불빛 배열이 다르고 신호등이 감지 범위 밖에 있음 | 실물 배열로 재학습하고 교차로 폭 조정 | 신호등 거리 **95 → 57 cm**, 범위 안으로 확보 |
| 비전 | 우회전 금지 표지를 30으로 잘못 읽음 | 3프레임 연속일 때만 표시 | 해당 영상 오표시 **2 → 0프레임** |
| 비전 | 멀리서 꺼진 후미등을 놓침 | 직전 위치와 색을 함께 추적 | Macro F1 **42.65 → 91.25%** |
| 관제 | QoS 불일치로 차간 추종이 작동하지 않음 | 교통 토픽 구독을 센서 QoS로 통일 | 앞차 뒤 **0.16 m** 자동 정지 |
| 주차 | 영상 가장자리 띠를 주차선으로 오인 | 가장자리 띠를 선 후보에서 제외 | 3~6회 연속 성공 |

---

## 저장소 구조

```
fms_repo_1/
├── Server/AMOAIServer/
│   ├── udp/                      # AI Interface: 영상 수신 · 비전 호출 · 결과 전달
│   └── Vision/                   # 차선·정지선 / 신호등·표지판 / 앞차·후미등
├── Service/
│   ├── AMOMainServer/            # Main Control(FMS) · DB 마이그레이션
│   └── AMOAIServer/Vision/       # 후미등 점멸 판정
├── Equipment/
│   ├── AMOVehicle/               # 주행(g3_drive) · 주차(parking) · 후미등
│   └── SignalKit/                # ESP32 신호등
├── UI/MainControllerPC/AMOAdmin/ # PyQt6 관제 화면
├── interfaces/                   # ROS 2 · TCP · HTTP 규격
├── experiments/                  # 인식 · 전송 · 탑승자 확인 실험
├── docker/                       # 비전 서비스 배포
├── maps/ · tests/
└── docs/                         # 설계 문서 · README 이미지 · 영상
```

## 실행

```bash
# 관제 서버 (로봇 없이 시뮬레이션)
cd Service/AMOMainServer/AmoMainControlService
uv sync
AMO_SIMULATION=1 AMO_DEV_PASSWORD='<개발용 비밀번호>' uv run amo-main-control

# 관제 화면 (다른 터미널, admin@amo.local로 로그인)
cd UI/MainControllerPC/AMOAdmin
uv sync && uv run amo-admin

# 비전 (.env에 AI 노트북 · 주행 노트북 · Pinky 주소 입력)
cd Server/AMOAIServer/udp
cp -n .env.example .env
bash run-link.sh drive     # 주행 노트북: 결과 수신
bash run-link.sh ai        # AI 노트북: 모델 준비 · 컨테이너 실행
bash run-link.sh camera    # AI 노트북: Pinky 카메라 송신
```

> 비전 모델은 원본 팀 저장소의 [Release](https://github.com/sesac-robotics/fms_repo_1/releases/tag/pinky-ai-interface-udp-v1.0.0)에서 받습니다. 자세한 내용은 [관제](Service/AMOMainServer/AmoMainControlService/README.md) · [비전](Server/AMOAIServer/Vision/README.md) · [주행](Equipment/AMOVehicle/AmoControlBoard/DrivingController/README.md) · [주차](Equipment/AMOVehicle/AmoControlBoard/DrivingController/parking/README.md) README에 있습니다.

---

## 팀원

| 이름 | 파트 | 역할 |
|---|---|---|
| 박병준 (팀장) | 주행 | 프로젝트 총괄 · 차량 주행 제어 |
| 이종서 | 관제 | 배차 · 경로 계획 · 교통 정리 |
| 이영준 | 관제 | 관제 화면 · 운행 관리 |
| 김상원 | 주행 | 차선 추종 · 커브·정지선 처리 |
| 장현우 | 비전 | 차선·정지선 인식 · 얼굴 인식 기반 탑승자 확인 |
| 김민지 | 비전 | 신호등 인식 모델 학습 · 표지판 인식 모델 선정·적용 · AI Interface · 영상 전송 · Docker 배포 |
| 성재민 | 주차 | 주차 칸 탐색 · 자동 주차 |
| 윤중호 | Cargo | 결착·분리 기구 설계 · 물리 시뮬레이션 |

원본 팀 저장소: [sesac-robotics/fms_repo_1](https://github.com/sesac-robotics/fms_repo_1)

## 발표 자료

<div align="center">

[![발표자료 미리보기](presentation_preview.png)](presentation.pdf)

</div>

> 이미지를 클릭하면 [presentation.pdf](presentation.pdf) 전체(117쪽)를 GitHub PDF 뷰어로 볼 수 있습니다.
