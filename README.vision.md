# AMoDE 비전 코드

이 폴더는 AI 노트북에서 실행할 **AI Interface와 Vision 3개**, 주행 노트북에서 실행할 **HTTP 수신 예제**를 함께 제공한다. 통합 실행 경로는 `Server/AMOAIServer/udp`다.

**Pinky 전방 카메라(640×480 JPEG) → UDP → AI Interface → HTTP로 Vision 3곳에 같은 사진 전달 → AI Interface가 결과를 취합 → HTTP JSON → 주행 노트북**

## 두 노트북에서 실행하기

두 노트북에 같은 폴더를 준비하고 각각 다음 명령을 실행한다.

```bash
cd Server/AMOAIServer/udp
cp -n .env.example .env
```

두 노트북의 `.env`에 같은 주소를 적는다. `AMO_AI_IP`는 AI 노트북, `AMO_DRIVING_IP`는 주행 노트북, `PINKY_IP`는 카메라를 송신할 차량이다.

| 순서 | 장비 | 명령 | 확인할 내용 |
| --- | --- | --- | --- |
| 1 | 주행 노트북 | `bash run-link.sh drive` | 기본 TCP 8080에서 HTTP 수신 대기 |
| 2 | AI 노트북 | `bash run-link.sh ai` | Interface와 Vision 컨테이너 3개 시작 |
| 3 | AI 노트북 | `bash run-link.sh camera` | Pinky 카메라가 기본 UDP 5002로 송신. 주행 노트북에 프레임별 JSON 출력 |

AI 노트북은 Linux amd64와 Docker Compose가 필요하다. 최초 실행 때 차선 V4 기본 이미지와 모델을 준비하며, 새 PC에서 차선·정지선의 실제 거리 좌표를 얻으려면 해당 Pinky의 실측 보정 YAML도 배치한다. 주행 노트북은 Python 수신기만 실행하면 된다. [모델 준비와 실행 안내](Server/AMOAIServer/udp/README.md)

## 주행팀이 연결할 지점

AI Interface가 주행 노트북의 `POST /vision/results`에 `application/json`으로 인식 결과를 보낸다. 주행팀은 **[drive_receiver.py](Server/AMOAIServer/udp/drive_receiver.py)의 DriveServer.record()**를 시작점으로 쓸 수 있다. 이 함수는 차량별로 새 촬영 시각인지 확인한 뒤 JSON을 출력한다. 해당 분기에서 관측값을 주행 모듈에 넘기면 된다. 자체 수신기를 작성한다면 본문을 검증해 수락한 뒤 **HTTP 204**를 반환한다. 주행 판단과 Pinky에 보낼 조향·속도 명령은 주행 모듈에서 구현한다. [전체 HTTP 규격](Server/AMOAIServer/udp/driving-http-contract.md)

| 주행에 필요한 값 | JSON에서 읽는 위치와 조건 |
| --- | --- |
| 어떤 차량의 몇 번째 관측인지 | `robot_id`로 차량을 구분하고 `frame_id`로 같은 사진의 결과를 대응한다. 순서는 `captured_at_ns`로 확인한다. |
| 차로 중심선·정지선 | `results.lane.valid`가 참이면 `results.lane.centerline.points_xy_m`를 읽는다. 정지선은 별도로 `results.lane.stop_line.status`가 `detected`일 때 `distance_m`를 읽는다. |
| 신호등·제한속도 | `results.traffic_lights[]`의 `type`과 `state`, `results.speed_signs[]`의 `limit_kmh`를 읽는다. |
| 앞차·후미등·간격 | 최상위 `vehicle.status`가 `detected`이면 전방 대상이 선택된 상태다. `taillight_valid`가 참일 때 점등 상태를, `range_status`가 `estimated`일 때 `front_bumper_gap_cm`를 사용한다. 거리 `null`은 미측정이다. |

아래는 실제 수신한 `frame_00003766.jpg`의 JSON에서 차량 관련 필드만 발췌한 예다.

```json
{
  "robot_id": "pinky_replay",
  "frame_id": "315072ca227847e518f2350e28e2dba0",
  "vehicle": {
    "status": "detected",
    "taillight_state": "RED",
    "taillight_valid": true,
    "range_status": "estimated",
    "front_bumper_gap_cm": 77.0,
    "distance_m": 0.77
  }
}
```

## 확인한 범위

같은 노트북에서 Pinky 송신 형식으로 녹화 JPEG 48장과 빈 화면 1장을 보냈다. 실제 Compose와 주행용 수신기를 거쳐 **49/49장**의 HTTP 204 응답과 수신 본문을 확인했다. 녹화 48장 중 30장에 앞차와 추정 거리가 있었고, 후미등 유효 판정은 16장(적색 3장, 좌측 황색 4장, 우측 황색 9장)이었다. 77.0cm는 팀의 카메라 보정값으로 계산한 예시다. 두 노트북 사이의 실차 Wi-Fi 전달과 줄자로 잰 앞차 거리 오차는 현장 검증 항목이다. [프레임별 수신 기록](experiments/ai_interface/udp/verification/vision3-http.jsonl)

### Server·docker 재배치 후 재시험

새 주행용 Compose로 AI Interface와 실제 Vision 세 개를 빌드하고, 같은 노트북에서 주행용 HTTP 수신기를 실행했다. 녹화 JPEG 48장과 빈 화면 1장 모두 같은 프레임 ID로 세 Vision의 응답과 HTTP 204를 확인했다. 수신기가 출력한 JSON 49건은 AI Interface의 전송 확인 본문과 모두 일치했다. 30장에서 앞차 간격을 추정했고 16장에서 후미등 상태가 유효했다. [재배치 후 프레임별 결과](experiments/ai_interface/udp/verification/server-layout-http.jsonl)

녹화 프레임의 차량 ID에는 실측 차선 보정이 없어 Vision 1은 `CALIBRATION_REQUIRED`를 반환했다. 별도로 시뮬레이션 보정을 넣어 직선 예시 이미지를 12회 연속 전송한 시험에서도 `NO_RELIABLE_CENTERLINE`을 반환했다. 실차 차선 좌표와 두 노트북 사이 Wi-Fi는 별도 검증 대상이다.

## 발표 52~62쪽과 코드의 대응

| 발표 | 이 통합본에서 확인할 내용 |
| --- | --- |
| 52~53쪽 · 역할과 시스템 구조 | 53쪽의 UDP 입력, 인식 세 그룹, AI Interface의 결과 취합과 주행 노트북 HTTP 수신이 구현되어 있다. 마지막 차량 구동은 주행팀 연동 구간이다. [Compose](docker/vision-driving.compose.yaml) |
| 54~55쪽 · 차선 | Vision 1은 V4로 좌우 차선·중심선 좌표를 반환한다. 55쪽의 V6 ROS 2 경로 발행과 지도·LiDAR 제어는 별도 연동 기록이다. |
| 56쪽 · 정지선 | OpenCV 정지선 검출은 일치한다. 슬라이드는 **앞범퍼 기준**을 표기하지만 현재 `stop_line.distance_m`는 **로봇 기준 좌표 원점에서 정지선 가까운 모서리까지의 전방 거리**다. 앞범퍼 기준으로 사용할 때는 해당 차량의 원점–범퍼 간 전방 오프셋을 빼야 한다. [거리 계산 코드](Server/AMOAIServer/Vision/driving_perception/stopline.py) |
| 57~59쪽 · 신호등과 표지판 | Vision 2에서 YOLO 신호등 검출, OpenCV 램프 위치별 밝기 판정, 30·50 제한속도 표지판 검출을 수행한다. [인식 코드](Server/AMOAIServer/Vision/traffic/inference.py) |
| 60쪽 · 주변 차량 | Vision 3에서 Pinky 차체와 후미등을 판정한다. 53쪽의 앞차 거리는 박스 하단을 지면에 투영해 추정하고, 관측 차량 앞범퍼 기준 cm로 전달한다. [차량 서비스](Server/AMOAIServer/Vision/vehicle/README.md) |
| 61쪽 · 탑승자 확인 | 노트북 카메라 2대로 얼굴과 라이브니스를 확인한 독립 시연이다. 현재 세 Vision의 Compose와 HTTP 응답 범위에서 제외된다. |
| 58·60·62쪽 · 성능 수치 | mAP, F1, Macro F1, 점등 정확도는 발표에 인용된 개별 평가 결과다. 위 49/49는 이번 통합 시험에서 수신을 확인한 프레임 수다. |

[비전 발표자료 53쪽](https://docs.google.com/presentation/d/1UWgDvVPxrDlhhoNtpEErBp2c3vqCJJu7Pue2TPYl8k0/edit#slide=id.p68)

## 기능별 폴더

| 작업 | 폴더와 시작점 |
| --- | --- |
| 실차 UDP 통합 | [Server/AMOAIServer/udp](Server/AMOAIServer/udp/README.md). Pinky JPEG → AI Interface → HTTP로 ① 차선·정지선 ② 신호등·표지판 ③ 차량·거리 서비스 → AI Interface → HTTP JSON으로 주행 PC. [주행용 Compose](docker/vision-driving.compose.yaml)로 실행한다. 차량 서비스는 차체와 후미등 ONNX 및 카메라 지면 투영으로 앞차, 후미등 상태, 앞범퍼 기준 간격(cm)을 반환한다. 양쪽 PC에서 udp/.env의 IP를 설정하고 udp/run-link.sh로 실행한다. [빨간 바닥·제한속도 제어 실험](experiments/ai_interface/udp/README.md)은 별도로 실행한다. |
| ROS 2 카메라 시험 | [experiments/ai_interface/ros2](experiments/ai_interface/ros2/README.md). 기존 브랜치의 독립 Compose 구성이다. 차선 서비스와 시험용 Vision을 사용한다. |
| UDP와 ROS 2 성능 비교 | [experiments/camera_transport_benchmark](experiments/camera_transport_benchmark/README.md). 같은 AI Interface로 들어온 프레임 지연, 누락, Vision 수신 로그를 집계한다. |
| 신호등 학습·단독 검출 | [experiments/perception/traffic_lights](experiments/perception/traffic_lights/README.md). models/에는 데이터 수집·전처리 코드, training/에는 학습 스크립트가 있다. run.sh는 YOLO 본체 검출과 OpenCV 점등 판정, --compare는 학습한 점등 분류기까지 실행한다. |
| 30·50 표지판 단독 검출 | [experiments/perception/speed_signs](experiments/perception/speed_signs/README.md). setup.sh로 모델을 준비하고 run.sh로 실행한다. |
| 바닥 화살표 · 초기 도로 영상 실험 | [road_arrows](experiments/perception/road_arrows/README.md)와 [traffic_rules_offline](experiments/perception/traffic_rules_offline/README.md). road_arrows의 Compose는 traffic_rules_offline에서 빌드한 Docker 이미지를 사용한다. |
| ESP32 모형 신호등 | [Device/esp32_traffic_lights](Device/esp32_traffic_lights/README.md). 빨강·노랑·초록 반복 점등 스케치와 빌드·업로드 스크립트다. |

## 실행 전에 준비할 파일

- **UDP 통합**의 가중치와 V4 Docker 이미지는 udp/setup-models.sh가 준비한다. 로컬 배포 파일 세 개가 있는 폴더도 인자로 지정할 수 있다. 차량별 실측 보정 YAML의 위치는 Server/AMOAIServer/Vision/driving_perception/calibration/이다.
- **신호등 단독 시험**의 기본 가중치는 traffic_lights/checkpoints/v2-best-epoch-010.pt이다. 노트북의 기존 파일은 ~/Desktop/traffic_lights/checkpoints/에 있다. OpenCV 판정 임곗값을 읽는 results/summary.json은 소스와 함께 보관했다.
- **바닥 화살표**는 기존 road_arrow_test/models/의 가중치와 original/의 입력 파일을 같은 상대 경로로 준비한다. 초기 도로 영상 실험은 기존 traffic_rules_test의 aihub188/trafficlight 및 각 모델·입력 폴더가 필요하다. 하위 실험 기록의 절대 경로는 당시의 원본 작업 폴더를 뜻한다.
- **ESP32**는 스케치에서 펌웨어를 빌드하거나 기존 배포본의 firmware/를 준비한 뒤 업로드한다.

## 이 사본에서 확인하기

실차 없이 UDP 처리와 주행 PC 수신기의 기존 테스트를 실행하려면 다음 명령을 사용한다.

```bash
cd experiments/ai_interface/udp
server_root="$(cd ../../../Server/AMOAIServer && pwd)"
PYTHONPATH="$server_root/udp:$server_root" python3 -B -m unittest discover -s tests
```
