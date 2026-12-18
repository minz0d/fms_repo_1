# AMO AI Interface — Pinky 영상과 주행 PC 결과 수신

Pinky → **UDP JPEG** → AI Interface → **HTTP POST /infer** → Vision 3개 → AI Interface → **HTTP POST /vision/results** → 주행 노트북.

| Vision | Docker 서비스 | 반환 내용 |
| --- | --- | --- |
| 1 | driving-perception | V4 좌우 차선·중심선과 OpenCV 정지선 검출. 로봇 기준 좌표 원점에서 정지선까지의 전방 거리(m). 차량별 보정 YAML 사용 |
| 2 | traffic-rules | 같은 사진을 한 번 디코딩해 신호등 검출·OpenCV 점등 판정, 30·50 표지판 검출, 기존 빨간 바닥 판정을 수행 |
| 3 | vehicle-perception | [앞차 검출·후미등 상태·앞범퍼 거리(cm)](vision/vehicle/README.md). 차체와 후미등 ONNX, 팀 카메라 보정값을 사용 |

주행팀용 JSON 필드, 실제 HTTP 수신 예시와 발표 페이지별 구현 범위는 [최상위 README](../../../README.vision.md)에 정리했다.

## IP만 바꿔서 실행

두 노트북에서 이 폴더로 이동한 뒤 `cp -n .env.example .env`를 실행하고 두 파일의 IP 세 개를 같은 값으로 편집한다. AMO_AI_IP는 AI 노트북, AMO_DRIVING_IP는 주행 노트북, PINKY_IP는 촬영할 Pinky다.

1. 주행 노트북에서 `bash run-link.sh drive`로 HTTP 수신기를 켠다.
2. AI 노트북에서 `bash run-link.sh ai`로 모델을 준비하고 컨테이너를 띄운다. 최초 준비에는 Docker와 아래 배포 모델이 필요하다.
3. AI 노트북에서 `bash run-link.sh camera`로 Pinky 카메라를 송신한다. Pinky의 핫스팟 설정에서 차량 ID를 읽을 수 없는 경우 `--robot-id pinky_de7b`처럼 실제 ID를 지정한다.
4. 주행 노트북 터미널의 `vehicle`에서 `status`, `taillight_state`, `taillight_valid`, `front_bumper_gap_cm`를 확인한다. 종료는 송수신 터미널에서 Ctrl+C, AI 노트북에서 `bash run-link.sh down`이다.

## 1. 작업 폴더

이 통합본을 양쪽 PC에 복사하고 각 PC에서 `experiments/ai_interface/udp`로 이동한다. 아래 IP와 차량 ID는 실험 예시다. 두 PC와 Pinky가 서로 접근할 수 있는 네트워크에서 실제 주소로 바꾼다. AI Interface PC에서는 UDP `5002`, 주행 PC에서는 TCP `8080`을 사용한다.

| 장비 | 실험 주소 | 요구 사항 |
| --- | --- | --- |
| Pinky | `192.168.15.23`, ID `pinky_e086` | Python 3, SSH 접속, `rpicam-vid` |
| AI Interface PC | `192.168.15.129` | Linux amd64, Docker Engine, Compose 2.24.4 이상, SSH 클라이언트, `unzip`, `curl` |
| 주행 PC | `192.168.15.132` | Python 3.12 |

## 2. 주행 PC에서 수신기 실행

```bash
python3 -B drive_receiver.py --bind 192.168.15.132 --port 8080 --source-ip 192.168.15.129
```

`--bind`는 주행 PC 주소, `--source-ip`는 판정 결과를 보내는 AI Interface PC 주소다. 연결되면 프레임별 JSON이 한 줄씩 출력된다. 주행 PC에는 모델이나 Docker를 설치할 필요가 없다.

## 3. AI Interface PC에서 모델과 Docker 실행

GitHub CLI로 팀 저장소에 접근 가능한 계정으로 로그인한다. 모델 준비는 AI Interface PC에서 버전별로 한 번 수행한다.

```bash
gh auth login
bash setup-models.sh
```

이 스크립트는 [`pinky-ai-interface-udp-v1.0.0` Release](https://github.com/sesac-robotics/fms_repo_1/releases/tag/pinky-ai-interface-udp-v1.0.0)에서 세 모델 파일을 확인한다. 파일별 고정 SHA-256을 검증하고 차선 V4 이미지를 Docker에 등록한다. 브라우저에서 Release 파일 세 개를 이미 받았다면 `bash setup-models.sh ~/Downloads`를 실행할 수 있다.

| 판정 | 배포 파일 |
| --- | --- |
| 차선 V4 | `amode-lane-v4_jazzy-cpu_linux-amd64.zip` |
| 신호등 | `v2-best-epoch-010.pt`와 저장소의 `models/signal_thresholds.json` |
| 30·50 표지판 | `yolov8s-best.pt` ([원본 모델](https://github.com/HanzlaAslam/road-sign-detection-yolo)) |

차선 좌표가 필요하면 실측한 차량별 YAML을 `vision/driving_perception/calibration/<차량 ID>.yaml`에 놓는다. 송신 카메라 해상도는 640×480이다. 보정 파일이 없는 경우에도 결과 JSON은 수신되며, 차선에는 `CALIBRATION_REQUIRED`가 표시된다. [카메라 보정 형식](vision/driving_perception/README.md#카메라-보정)

```bash
export AMO_UDP_BIND=192.168.15.129
export AMO_UDP_PORT=5002
export AMO_DRIVING_HTTP_URL=http://192.168.15.132:8080/vision/results

curl -fsS http://192.168.15.132:8080/health
docker compose up -d --build --wait
bash run.sh "$AMO_UDP_BIND" --sender-only \
  --pinky-host pinky@192.168.15.23 --robot-id pinky_e086 --fps 10
```

`run.sh`는 카메라 코드와 통신 모듈을 SSH로 Pinky에 복사하고 카메라 송신을 시작한다. 카메라에서 나오는 실제 영상 전송은 UDP를 사용한다. 카메라를 쓰는 기존 프로세스가 있다면 종료한 뒤 시작한다. 위 Compose에는 AI Interface 1개와 판정 서비스 3개가 들어 있다.

## 4. 영상과 JSON 확인

- AI Interface PC의 브라우저에서 [표지판 바운딩 박스와 같은 프레임의 수신 JSON](http://127.0.0.1:18082/)을 확인한다. [원본 영상](http://127.0.0.1:18082/preview.mjpg)과 [JSON 원본](http://127.0.0.1:18082/results/latest.json)도 열 수 있다.
- 주행 PC 터미널에서 `results.lane`, `results.traffic_lights`, `results.speed_signs`를 확인한다. 같은 `frame_id`로 묶인다. [결과 형식](driving-http-contract.md)
- 송신 확인은 아래 로그에서 `Driving HTTP acknowledged`를 찾는다. 주행 PC가 HTTP 204로 응답했다는 뜻이다.
- 표지판 결과에는 제한속도, 신뢰도와 영상 좌표가 있다. 검출 신뢰도 기준은 0.85이며, 한 프레임에서 30과 50이 동시에 감지되면 신뢰도가 가장 높은 박스 하나를 전송한다. 거리 필드는 후속 작업이다.

표지판만 연결할 때는 `AMO_DRIVING_HTTP_URL`의 경로를 `/vision/speed-signs`로 지정한다. 제어 PC의 JSON은 검출 시 `{"detected":true,"limit_kmh":30}`, 미검출 시 `{"detected":false,"limit_kmh":null}` 형식이다. 미리보기의 박스 좌표와 신뢰도는 AI Interface에서 표시한다.

```bash
docker compose logs -f --tail=20 ai-interface
```

송신기와 수신기는 각각 `Ctrl+C`로 종료한다. AI Interface PC에서 서버를 시작한 터미널의 환경변수를 유지한 상태로 아래 명령을 실행한다.

```bash
docker compose down
```

## 5. 제어 PC에서 속도 상한 연습

`drive_control_demo.py`는 수신기의 JSON을 받아 주행 요청 속도에 상한을 적용한 뒤 Twist 값을 JSON으로 출력한다. 기존 수신 로그를 보면서 테스트할 수 있다.

```bash
tail -n 0 -F receiver.log | python3 -B drive_control_demo.py --zone red --speed 0.12
```

예제의 Pinky 속도 상한은 30 구역에서 0.03 m/s, 50 구역에서 0.08 m/s다. `--zone`에는 확인된 구간 상태를 넣는다. 진입 전 감속은 `approach`, 빨간 구역 안은 `red`, 이탈을 확인한 뒤는 `outside`로 지정한다. 표지판 검출값은 `detected_limit_kmh`에서 볼 수 있고, 구간 상태가 적용값을 정한다. 모터 제어에 연결할 때는 주행 노드에서 `calculate_command()`를 호출하고 반환된 Twist 값을 사용한다.

표지판 전용 수신 로그를 입력할 때는 `--speed-signs-only`를 추가한다. 이 입력은 현재 수신되는 로그로 시험한다.

### 표지판 미검출에 따른 속도 전환과 바닥 교차 확인

AI Interface는 같은 프레임의 표지판과 OpenCV 바닥 판정을 제어 PC의 `POST /vision/drive-state`에 보낸다. 이 테스트에서는 기존 수신기의 포트를 8082로 설정하고 AI Interface를 `AMO_DRIVING_HTTP_URL=http://127.0.0.1:8082/vision/drive-state`로 실행한다.

```json
{"detected":true,"limit_kmh":50,"floor":{"entry":"clear","exit":"red"}}
```

제어 PC의 `red_floor_drive.py`는 같은 수신기의 최신 관측을 읽고 속도 명령을 검증용 JSON으로 출력한다. 같은 PC에서 실행하면 `--show`로 기존 카메라 영상에 기준선을 표시한다.

```bash
python3 -B red_floor_drive.py --speed 0.08 --show
```

- 30은 처음에는 보이지 않아도 신뢰도 기준을 통과한 첫 검출에서 기억한다. 30이 보이는 동안 현재 제한을 유지하고 새 영상에서 30이 3프레임 연속 보이지 않으면 감속한다. 50은 3개 연속 프레임에서 검출돼야 기억한다. 50은 표지판이 3프레임 연속 사라지고 `Entry`와 `Exit`가 모두 3프레임 연속 `clear`가 되면 3초 대기를 시작한다. 두 조건이 3초간 유지된 뒤 첫 새 프레임에서 50을 적용한다. 조건이 깨지면 대기 시간을 다시 센다. 바닥에 빨강이 남거나 판정이 불확실하면 50을 대기 상태로 유지한다.
- 화면의 `Floor check`는 적용값 30에 빨간 바닥, 50에 일반 바닥이 대응하는지 보여 준다. 두 칸의 판정이 다르거나 불확실하면 `inconclusive`로 표시한다.
- 처음 켰을 때는 50 상한에서 시작한다. 수신이 끊기거나 오래된 결과만 있으면 0 속도 명령을 출력한다. 주행 중 통신이 끊겼다가 복구되면 30 상한에서 다시 시작한다.

`AMO_FLOOR_ENTRY_ROW=0.65`와 `AMO_FLOOR_EXIT_ROW=0.90`은 영상 위에서부터 잰 기준선 높이 비율의 초깃값이다. AI Interface를 띄울 때 이 환경변수를 설정하고, 미리보기의 `--entry-row`와 `--exit-row`도 같은 값으로 실행한다. 미리보기에서 `Q`를 누르면 종료한다.

### 키보드 조종으로 실제 속도 상한 검증

같은 PC에서 위 제어 수신기를 8082에 실행하고, 카메라 송신을 시작한다. 인증된 Pinky SSH 제어 소켓을 인자로 전달한다.

```bash
bash run_floor_teleop.sh /tmp/pinky-ssh/socket pinky@192.168.4.1
```

키보드 텔레옵은 `/pinky_teleop/cmd_vel_requested`에 요청을 보내고, Pinky에서 제한기가 적용한 속도만 `/cmd_vel`로 전달한다. `i` 전진, `,` 후진, `j/l` 회전, `k` 정지, `Ctrl+C` 종료다. 전진·후진은 한 번 누르면 계속 움직이고 `k`로 정지한다. 회전은 키를 누르는 동안만 유지된다. 영상 또는 키보드 연결이 끊기면 정지하며 다시 움직이려면 새 입력이 필요하다. 상태 로그의 `requested_mps`, `cap_mps`, `sent_mps`에서 각각 키보드 요청 속도, 현재 상한, 모터 노드에 보내는 속도를 확인한다.

### 근접 표지판과 가까운 바닥으로 속도 전환하기

기본 텔레옵은 기존 표지판 미검출 방식을 사용한다. 새 방식은 텔레옵 실행 시 `PINKY_NEAR_HEIGHT_PX`를 지정해 선택한다. 근접 기준은 감속하려는 위치에서 **실제 카메라 영상에 잡힌 30 표지판 박스의 높이(px)**다.

1. 기존 실험과 같은 환경변수로 AI Interface 이미지를 다시 빌드해 실행하고, 제어 PC에서 갱신된 `drive_receiver.py`를 기존 인자로 다시 실행한다. 같은 프레임에서 선택한 표지판의 박스 높이가 HTTP 헤더 `X-Sign-Height-Px`로 전달된다.
2. 카메라를 송신한 상태에서 아래 첫 명령을 실행한다. Pinky를 원하는 감속 위치에 세우고 `limit_kmh`가 30인 프레임의 `sign_height_px`를 여러 번 읽어 기준값을 정한다. 모니터는 모터 명령을 보내지 않는다.
3. 아래 60은 명령 예시다. 두 번째와 세 번째 명령에서 60을 실측값으로 바꾼다. SSH 소켓은 현재 연결에 사용 중인 경로를 넣는다.

```bash
python3 -B proximity_floor_drive.py
python3 -B proximity_floor_drive.py --near-height-px 60
PINKY_NEAR_HEIGHT_PX=60 bash run_floor_teleop.sh /tmp/pinky-ssh/socket pinky@192.168.4.1
```

처음에는 50 상한(0.08 m/s)이다. 일반 바닥에서는 전진 명령을 내보내는 동안 30 표지판 높이가 기준 이상으로 3프레임 연속 확인돼야 30 상한(0.03 m/s)을 적용한다. 가까운 바닥 영역(`Exit`)이 빨강이면 첫 판정부터 30이다. 빨간 구간 안에서 50을 3프레임 연속 확인한 경우에만, 가까운 바닥이 일반색으로 바뀌고 그 상태가 연속 3초 유지되면 50으로 올린다. 이때 50 표지판이 화면에 남아 있어도 된다. 빨강이나 판정 불가가 끼면 3초를 다시 센다. 구간을 벗어나면 50을 본 기록을 비우고, 영상 단절 시에는 텔레옵이 정지한다.

**근접 확인 후 미검출 모드.** 화면 미리보기에서 아래 명령으로 같은 규칙을 시험할 수 있다. 640×480 영상에서 160 px는 박스 세로 길이가 화면 높이의 1/3인 시험값이다. `30 armed: True`는 근접 기준 이상인 30을 3프레임 연속 확인해 통과를 기다린다는 뜻이다. 이후 새 프레임에서 30이 3번 연속 사라지면 감속한다. 중간에 30이 다시 보이면 미검출 횟수를 처음부터 센다. 빨간 바닥에서는 즉시 30을 적용한다. 미리보기는 전진을 가정하며 바퀴를 움직이지 않는다.

```bash
python3 -B floor_preview.py --after-loss-px 160
PINKY_AFTER_LOSS=1 PINKY_NEAR_HEIGHT_PX=160 bash run_floor_teleop.sh /tmp/pinky-ssh/socket pinky@192.168.4.1
```

## 실차 UDP 카메라 확인

위 2~3절의 주행 수신기와 환경변수를 먼저 설정한다. 기본 UDP 포트는 5002다.

## Pinky 1대 실행

노트북에는 Docker Compose와 SSH 클라이언트가, Pinky에는 Python 3과 `rpicam-vid`가 필요하다. 두 기기를 같은 Wi‑Fi에 연결한다. 이 폴더에서 아래를 실행한다.

```bash
bash run.sh 192.168.4.14 --robot-id pinky_de7b --pinky-host pinky@192.168.4.1 --frames 30
```

`192.168.4.14`는 노트북 IP, `192.168.4.1`은 Pinky IP의 예시다. `run.sh`는 컨테이너를 띄운 뒤 송신 코드를 Pinky의 `/tmp/amo-ai-udp`에 복사한다. 카메라는 5 FPS로 촬영하고 Vision 전달 대상 사진은 Pinky의 `/tmp/amo-ai-udp/live.jpg`에도 저장한다. `--frames 30`을 빼면 `Ctrl+C`를 누를 때까지 전송한다.

```bash
docker compose logs -f --tail 20 ai-interface driving-perception traffic-rules vehicle-perception
```

- `UDP live received`는 AI Interface에서 JPEG 재조립을 완료한 기록
- `HTTP Vision results … 1:OK 2:OK 3:OK`는 같은 프레임을 Vision 3곳에서 확인한 기록
- 미리보기는 `http://127.0.0.1:18082/preview.mjpg`에서 확인할 수 있다. `ffplay`가 설치돼 있으면 창이 자동으로 열리며 `--no-preview`로 끌 수 있다.
- 실시간 전송에 지연 측정을 추가할 때는 실행 명령에 `--measure-udp`를 붙인다.

### 차선 결과를 같은 Pinky에서 확인하기

Pinky와 노트북을 같은 네트워크에 연결한 뒤 이 폴더에서 실행한다. `--lane-results`는 Vision 1의 차선 JSON을 사진을 보낸 Pinky의 UDP 소켓으로 돌려준다.

```bash
bash run.sh 192.168.4.14 --robot-id pinky_de7b --pinky-host pinky@192.168.4.1 --frames 30 --lane-results
```

별도로 AI Interface를 띄우고 `--sender-only`로 연결할 때는 Compose 시작 명령에도 `AMO_PINKY_LANE_RESULTS=1`을 설정한다.

Pinky 송신기의 터미널에 `Pinky 차선 결과`와 함께 차량 ID, 프레임 ID, `lane` JSON이 출력된다. 실제 차선 좌표를 보려면 [차량별 카메라 보정](vision/driving_perception/README.md#카메라-보정)이 필요하다. 보정 파일 없이도 `valid: false`와 `CALIBRATION_REQUIRED`가 돌아오는지 확인할 수 있다. 수신 확인용 결과이며 Pinky 모터 제어에는 연결되지 않는다.

## Pinky 여러 대 실행

모든 기기가 공통 네트워크에 있는 상태에서 첫 명령을 노트북에서 한 번 실행한다. 두 번째 명령은 차량별로 고유 ID와 IP를 넣어 별도 터미널에서 실행한다.

```bash
AMO_UDP_BIND=192.168.4.14 docker compose up -d --build --wait
bash run.sh 192.168.4.14 --sender-only --robot-id pinky_de7b --pinky-host pinky@192.168.4.1
```

각 차량의 처리 여부는 로그의 `robot=` 값으로 확인한다. 실행을 마치면 송신 스크립트를 종료하고 `docker compose down`을 실행한다.
