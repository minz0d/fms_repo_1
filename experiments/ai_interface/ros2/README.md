# AMO AI Interface — ROS 2

Pinky별 `/amo/<차량 ID>/camera/compressed` 토픽에서 JPEG를 받고, AI Interface가 같은 JPEG를 Vision 3곳에 HTTP로 전달한다. 발행과 구독에는 ROS 2 Jazzy와 Fast DDS, Best Effort, 큐 깊이 1을 사용한다. Pinky 송신기와 AI Interface는 기본 ROS 2 도메인 ID 37을 사용한다. 별도로 실행하는 ROS 2 노드도 같은 도메인 ID를 지정한다.

처음 실행하기 전에 [Vision 1 이미지와 카메라 보정 준비](vision/driving_perception/README.md)를 확인한다.

## Pinky 1대 실행

노트북에는 Docker Compose와 SSH 클라이언트가, Pinky에는 ROS 2 Jazzy와 `rpicam-vid`가 필요하다. 두 기기를 같은 Wi‑Fi에 연결한다. 이 폴더에서 아래를 실행한다.

```bash
bash run.sh 192.168.4.14 --robot-id pinky_de7b --pinky-host pinky@192.168.4.1 --frames 30
```

`192.168.4.14`는 노트북 IP, `192.168.4.1`은 Pinky IP의 예시다. `run.sh`는 컨테이너를 띄운 뒤 송신 코드를 Pinky의 임시 폴더로 복사하고 카메라를 실행한다. `--frames 30`을 빼면 `Ctrl+C`를 누를 때까지 전송한다.

```bash
docker compose logs -f --tail 20 ai-interface driving-perception traffic-rules direction-recognition
```

- `ROS live received`는 AI Interface에서 토픽의 JPEG를 받은 기록
- `HTTP Vision results … 1:OK 2:OK 3:OK`는 같은 프레임을 Vision 3곳에서 확인한 기록
- 미리보기는 `http://127.0.0.1:18080/preview.mjpg`에서 확인할 수 있다. `ffplay`가 설치돼 있으면 창이 자동으로 열리며 `--no-preview`로 끌 수 있다.

### 차선 결과를 같은 Pinky에서 확인하기

Pinky와 노트북을 같은 네트워크에 연결한 뒤 이 폴더에서 실행한다. PINKY-01인 `pinky-de7b`의 ROS 도메인은 `30`이다. `--lane-results`는 `/amo/pinky_de7b/perception/lane` 토픽에 Vision 1의 차선 JSON을 발행하고, Pinky에 해당 토픽의 구독을 추가한다.

```bash
ROS_DOMAIN_ID=30 bash run.sh 192.168.4.14 --robot-id pinky_de7b --pinky-host pinky@192.168.4.1 --frames 30 --lane-results
```

별도로 AI Interface를 띄우고 `--sender-only`로 연결할 때는 Compose 시작 명령에도 `AMO_PINKY_LANE_RESULTS=1`을 설정하고, Pinky의 ROS 도메인과 AI Interface의 도메인을 맞춘다.

Pinky 송신기의 터미널에 `Pinky 차선 결과`와 함께 차량 ID, 프레임 ID, `lane` JSON이 출력된다. 실제 차선 좌표를 보려면 [차량별 카메라 보정](vision/driving_perception/README.md#카메라-보정)이 필요하다. 보정 파일 없이도 `valid: false`와 `CALIBRATION_REQUIRED`가 돌아오는지 확인할 수 있다. 수신 확인용 결과이며 Pinky 모터 제어에는 연결되지 않는다.

## Pinky 여러 대 실행

모든 기기가 공통 네트워크에 있는 상태에서 첫 명령을 노트북에서 한 번 실행한다. `AMO_ROBOT_IDS`에는 차량 ID를 쉼표로, `AMO_PINKY_IP`에는 차량 IP를 세미콜론으로 구분해 적는다. 두 번째 명령은 차량별로 ID와 IP를 넣어 별도 터미널에서 실행한다.

```bash
AMO_ROBOT_IDS='pinky_de7b,pinky_second' AMO_PINKY_IP='192.168.4.1;192.168.4.2' docker compose up -d --build --wait
bash run.sh 192.168.4.14 --sender-only --robot-id pinky_de7b --pinky-host pinky@192.168.4.1
```

각 차량의 처리 여부는 로그의 `robot=` 값으로 확인한다. 실행을 마치면 송신 스크립트를 종료하고 `docker compose down`을 실행한다.
