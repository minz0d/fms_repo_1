# 비전과 신호등 제어 (Vision)

핑키 프로(Pinky Pro)의 **전방 카메라로 찍은 사진 한 장**에서 차로, 교차로 신호, 제한속도와 앞차를 읽어 주행 노트북에 전달합니다. 조향과 속도는 주행 모듈이 결정합니다.

- **Vision 1**은 좌우 차선과 차로 중심선을 찾고, 정지선까지 몇 m 남았는지 계산합니다.
- **Vision 2**는 신호등에서 켜진 색과 제한속도 표지판의 숫자(30·50 km/h)를 읽습니다.
- **Vision 3**은 여러 차량 중 앞차를 골라 후미등 상태와 내 차 앞범퍼에서 앞차까지의 간격을 구합니다.
- **ESP32 교차로 신호등 제어**, **차량 후미등 표시와 의도 판독**, **두 카메라로 탑승자 확인**은 각각 따로 실행합니다.

[Vision 1 · 차선](driving_perception/README.md) · [Vision 2 · 신호등과 표지판](traffic/inference.py) · [Vision 3 · 앞차](vehicle/README.md) · [AI Interface 실행 안내](../udp/README.md)

처음이라면 아래 사진을 보고 [저장한 결과 읽기](#저장한-결과-읽기)부터 해 보세요. Python 3만 있으면 됩니다.

![전방 카메라로 본 빨간 후미등과 앞차](https://raw.githubusercontent.com/sesac-robotics/fms_repo_1/4da1a4b49b82a9b8e3010354f42fa5ff998d08f9/experiments/pinky_light_project/dataset/images/test/frame_00003766.jpg)

`frame_00003766.jpg` · Vision 3이 추정한 간격은 **77.0 cm**, 후미등은 **적색**입니다. 이 한 장만으로는 앞차가 제동 중인지 비상등을 깜빡이는 중인지 알 수 없습니다.

## 결과 요약

[통합 시험](../../../README.vision.md)에서는 노트북 한 대에서 녹화 영상 48장과 빈 화면 1장을 전송했습니다. [수신 기록 49건](../../../experiments/ai_interface/udp/verification/server-layout-http.jsonl)에서 확인한 값입니다.

| 구분 | 결과 |
|---|---|
| 주행 수신기까지 전달 | **49 / 49** 프레임에서 HTTP 204와 수신 본문 확인 |
| 앞차 선택과 간격 추정 | 녹화 영상 **30 / 48**장 |
| 유효한 후미등 판정 | 녹화 영상 **16 / 48**장 (적색 3, 왼쪽 황색 4, 오른쪽 황색 9) |
| 유효한 차로 중심선 | **0 / 49**. 재생용 차량 ID에 보정값이 없어 모두 `CALIBRATION_REQUIRED` |

위 표는 각 단계에서 결과가 나온 횟수를 보여 줍니다. 별도 [신호등 시험](../../../experiments/perception/traffic_lights/README.md)에서 OpenCV의 점등 색상 정확도는 **99.01%**였습니다. 이미 신호등 부분만 잘라 낸 2,730장을 사용해 전체 화면에서 신호등을 찾는 단계는 평가에서 빠졌습니다.

## 전방 카메라 (640×480)

아래 두 장은 같은 촬영에서 나온 서로 다른 프레임입니다. 좌우는 **앞차 기준**이며 간격은 추정값입니다.

| 4270번 · 왼쪽 황색 | 4279번 · 오른쪽 황색 |
|---|---|
| ![왼쪽 황색 판정 프레임](https://raw.githubusercontent.com/sesac-robotics/fms_repo_1/4da1a4b49b82a9b8e3010354f42fa5ff998d08f9/experiments/pinky_light_project/dataset/images/test/frame_00004270.jpg) | ![오른쪽 황색 판정 프레임](https://raw.githubusercontent.com/sesac-robotics/fms_repo_1/4da1a4b49b82a9b8e3010354f42fa5ff998d08f9/experiments/pinky_light_project/dataset/images/test/frame_00004279.jpg) |
| `LEFT_YELLOW` · 82.29 cm | `RIGHT_YELLOW` · 81.73 cm |

맨 위 3766번 사진에서는 Vision 2가 `vehicle_signal / yellow`로 잡은 영역 안에 Vision 3의 빨간 후미등 박스가 들어갑니다. **후미등을 교차로 신호등으로 잘못 읽었을 수 있습니다.** 두 결과가 겹치면 원본의 위치와 검출 박스를 함께 확인하세요.

## 구조

```text
Server/AMOAIServer/
  udp/
    pinky/                   전방 카메라 JPEG 송신
    server/                  영상 수신, 세 서비스 호출, 결과 취합과 전송
    drive_receiver.py        주행 노트북의 HTTP 수신 예제
    run-link.sh              장비별 실행 스크립트
  Vision/
    driving_perception/      Vision 1 · V4 차선, OpenCV 정지선, 차량별 보정
    traffic/                 Vision 2 · 신호등과 제한속도 표지판
    vehicle/                 Vision 3 · 앞차, 후미등, 간격 추정
docker/vision-driving.compose.yaml    AI 노트북의 컨테이너 구성
experiments/ai_interface/udp/        수신 기록과 자동 시험
```

```mermaid
flowchart LR
  P["Pinky Pro"] -->|UDP 5002| I["AI Interface"]
  subgraph AI["AI 노트북"]
    I <-->|18121| L["Vision 1<br/>차선 · 정지선"]
    I <-->|18122| S["Vision 2<br/>신호등 · 표지판"]
    I <-->|18123| V["Vision 3<br/>앞차 · 후미등"]
  end
  I -->|HTTP 8080| D["주행 노트북"]
```

## 동작 순서 (카메라 한 프레임)

```mermaid
sequenceDiagram
  participant P as Pinky
  participant I as AI Interface
  participant V as Vision 1 · 2 · 3
  participant D as 주행 수신기
  P->>I: JPEG
  I->>V: POST /infer (같은 사진을 병렬로 전송)
  V-->>I: 서비스별 결과
  I->>I: robot_id와 frame_id로 결과 취합
  I->>D: POST /vision/results
  D-->>I: HTTP 204
```

[주행 수신기](../udp/drive_receiver.py)의 `DriveServer.record()`는 차량별로 `captured_at_ns`가 더 최신인 결과만 출력합니다. HTTP 204는 수신 확인입니다. 이 응답만으로 Main Control에 판정이 저장되거나 차량 상태가 바뀌지는 않습니다. 각 값은 [HTTP 명세](../udp/driving-http-contract.md)에 따라 따로 확인합니다.

| 항목 | JSON에서 확인할 값 |
|---|---|
| [차선·정지선](driving_perception/README.md) | `results.lane.valid`가 참이면 `centerline.points_xy_m`를 읽습니다. 같은 차선 결과에서 `stop_line.status=detected`이면 `stop_line.distance_m`는 **로봇 좌표 원점**에서 정지선까지의 거리입니다. |
| [신호등](traffic/inference.py) | `results.traffic_lights[]`의 `type`과 `state`를 봅니다. `unknown`은 색상 판정 보류입니다. |
| [제한속도](../../../experiments/perception/speed_signs/README.md) | `results.speed_signs[].limit_kmh`는 표지판에 적힌 속도입니다. |
| [앞차·후미등](vehicle/README.md) | 최상위 `vehicle.status=detected`이면 앞차가 선택됐습니다. `taillight_valid`가 참이면 `taillight_state`를, `range_status=estimated`이면 `front_bumper_gap_cm`를 읽습니다. 거리가 `null`이면 미측정입니다. |

신호등과 표지판의 빈 배열은 미검출입니다. 결과 항목 자체가 없으면 `errors`를 확인하세요.

## 설치·빌드

저장한 결과만 읽으려면 이 단계를 건너뜁니다. 실시간 시험은 두 노트북에 같은 버전의 저장소를 준비하고 Pinky까지 서로 통신할 수 있는 네트워크에서 진행합니다.

- **AI 노트북**은 Linux amd64, Docker Engine, Compose 2.24.4 이상, SSH 클라이언트, `unzip`, `curl`을 준비합니다.
- **주행 노트북**은 Python 3.12, **Pinky**는 Python 3, SSH 접속과 `rpicam-vid`가 필요합니다.

두 노트북에서 각각 저장소 루트를 기준으로 실행합니다.

```bash
cd Server/AMOAIServer/udp
cp -n .env.example .env
```

두 `.env`에 AI 노트북(`AMO_AI_IP`), 주행 노트북(`AMO_DRIVING_IP`), Pinky(`PINKY_IP`)의 실제 주소를 같은 값으로 적습니다. 차선 좌표가 필요하면 AI 노트북의 `../Vision/driving_perception/calibration/<robot_id>.yaml`에 해당 차량의 실측 보정값을 넣습니다. [모델 준비와 보정 안내](../udp/README.md)

## 사용법

### 저장한 결과 읽기

저장소 루트에서 아래 코드를 실행하면 위 세 사진의 결과를 대조할 수 있습니다. 카메라와 모델은 사용하지 않습니다.

```bash
python3 - <<'PY'
import json
from pathlib import Path

log = Path("experiments/ai_interface/udp/verification/server-layout-http.jsonl")
for line in log.read_text().splitlines():
    row = json.loads(line)
    if row["input"] not in {"frame_00003766.jpg", "frame_00004270.jpg", "frame_00004279.jpg"}:
        continue
    report = row["received"]
    car = report["vehicle"]
    if car["range_status"] == "estimated" and car["taillight_valid"]:
        print(row["input"], car["front_bumper_gap_cm"], "cm", car["taillight_state"])
    if row["input"] == "frame_00003766.jpg":
        print(report["results"]["lane"]["failure_reason"])
        print(report["results"]["traffic_lights"][0]["box"])
        print([round(x) for x in car["taillight_bbox_xyxy"]])
PY
```

```text
frame_00003766.jpg 77.0 cm RED
CALIBRATION_REQUIRED
[263, 155, 310, 178]
[269, 160, 306, 173]
frame_00004270.jpg 82.29 cm LEFT_YELLOW
frame_00004279.jpg 81.73 cm RIGHT_YELLOW
```

두 좌표 목록은 차례로 신호등과 후미등 박스입니다. 각 박스는 왼쪽 위와 오른쪽 아래의 픽셀 좌표 `[x1, y1, x2, y2]`로 표시합니다.

### 실물 핑키에서 30프레임 받기

설치 단계에서 열어 둔 `Server/AMOAIServer/udp`에서 아래 순서로 실행합니다. 주행 수신기는 켜 둡니다.

| 순서 | 장비 | 명령 | 확인할 내용 |
|---|---|---|---|
| 1 | 주행 노트북 | `bash run-link.sh drive` | TCP 8080 수신 대기 |
| 2 | AI 노트북 | `bash run-link.sh ai` | 모델 준비, [컨테이너 4개](../../../docker/vision-driving.compose.yaml) 빌드와 시작 |
| 3 | AI 노트북 | `bash run-link.sh camera --frames 30` | Pinky가 영상을 보내고 주행 터미널에 JSON 출력 |

AI 노트북의 [미리보기](http://127.0.0.1:18082/)에서 영상과 결과를 대조합니다. 수신이 없으면 별도 터미널의 같은 폴더에서 `bash run-link.sh logs ai-interface`로 로그를 확인합니다. 종료할 때 수신기는 `Ctrl+C`, AI 노트북은 `bash run-link.sh down`을 사용합니다.

### 신호등과 후미등을 따로 시험하기

교차로 신호등과 차량 후미등은 각 PR의 안내서에 따라 별도로 실행합니다.

- **ESP32 교차로 신호등** ([#28](https://github.com/sesac-robotics/fms_repo_1/pull/28) · [SignalTimeline](https://github.com/sesac-robotics/fms_repo_1/blob/dc3ccd072c7a840d8365836d640bc8b95da8c08f/Equipment/SignalKit/SignalController/SignalTimeline/README.md)) — 웹에서 A·B·C별로 색을 선택하거나 시간표를 재생합니다. 기본 미리보기는 A → B → C 순으로 녹색 10초, 황색 3초, 전체 적색 2초씩 **45초마다 반복**합니다. 실물 연동을 켜면 각 보드의 회신을 확인합니다. 실물 연동 중 수동 명령을 내리면 재생이 일시 정지됩니다. 카메라가 본 색은 Vision 2에서 별도로 확인합니다.
- **차량 후미등** ([#25](https://github.com/sesac-robotics/fms_repo_1/pull/25) · [여섯 가지 표시 규약](https://github.com/sesac-robotics/fms_repo_1/blob/ebb4c990c789ab2695c62cc625ed1571a06ba46b/interfaces/vehicle_lights/README.md)) — 내 차의 주행 상태에 맞춰 LED를 켭니다. 앞차를 읽을 때는 같은 차의 점등 순서를 추적합니다. 예를 들어 적색이 계속되면 제동·정지, 적색과 소등이 반복되면 비상 표시입니다. 판독기의 `intention_valid`를 확인합니다.

### 승객 확인

차량 내부 카메라 영상은 승객의 탑승을 안면 인식으로 확인하는 데 사용합니다. 모자이크가 얼굴 특징을 가리면 인식할 수 없으므로 인식 입력에는 모자이크를 적용하지 않습니다. 관제 화면에 표시하는 영상은 별도의 처리 경로에서 관리합니다.

[두 카메라 실험](../../../experiments/doublecam_face_recognize/README.md)([#34](https://github.com/sesac-robotics/fms_repo_1/pull/34))은 전방 인식 서비스와 별도로 실행합니다. 등록 얼굴과의 일치 여부, 코 주변의 깊이 차이, 고개 회전을 함께 확인합니다. 기존 보정은 엄격한 기준을 통과하지 못했습니다. 실험의 PASS는 시연 조건 충족을 뜻합니다. 차량 카메라와 관제의 탑승 처리 연동은 별도 작업입니다.

[AMO 회의 결정표](https://k8c1.atlassian.net/wiki/spaces/K8C1sesac/database/11763726)

## 시험

Python 3.12에 NumPy와 OpenCV가 설치된 환경에서 저장소 루트 기준으로 실행합니다. 실차 없이 수신기와 영상 처리 관련 테스트 26개를 확인할 수 있습니다.

```bash
cd experiments/ai_interface/udp
server_root="$(cd ../../../Server/AMOAIServer && pwd)"
PYTHONPATH="$server_root/udp:$server_root" python3 -B -m unittest discover -s tests
```

두 노트북 사이의 Wi-Fi 전송, 차량별 보정 후 차선 좌표, 줄자로 잰 앞차 간격과 추정값의 차이는 현장에서 따로 확인합니다.

Confluence 시험 기록 · [차선 V4](https://k8c1.atlassian.net/wiki/spaces/K8C1sesac/pages/7078191) · [신호등과 제한속도](https://k8c1.atlassian.net/wiki/spaces/K8C1sesac/pages/8290746) · [앞차와 후미등](https://k8c1.atlassian.net/wiki/spaces/K8C1sesac/pages/21528578) · [G-3 교차로](https://k8c1.atlassian.net/wiki/spaces/K8C1sesac/pages/33423361) · [3D 라이브니스](https://k8c1.atlassian.net/wiki/spaces/K8C1sesac/pages/18645011)

## 개발 규칙

- [팀 통합 PR #33](https://github.com/sesac-robotics/fms_repo_1/pull/33)에 포함된 전방 인식의 실행 방법은 [통합 안내서](../../../README.vision.md)를 따릅니다. 주행팀과 주고받는 값의 이름이나 단위를 바꿀 때는 HTTP 명세와 수신 시험을 함께 확인합니다.
- [저장소 규칙](../../../AGENTS.md)과 [작업 절차](../../../docs/workflow.md)에 따라 `feature/*`에서 `dev`로 PR을 보냅니다. 장비별 `.env`, 실측 보정값, 모델 가중치와 개인 촬영 자료는 커밋에서 제외합니다.
