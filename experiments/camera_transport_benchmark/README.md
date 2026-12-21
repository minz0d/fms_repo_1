# AMO AI Interface와 Vision 통신 시험

Pinky 카메라의 JPEG를 **ROS 2 토픽** 또는 **직접 UDP**로 노트북의 AMO AI Interface에 보낸다. 두 방식 모두 수신한 JPEG를 같은 Vision 세 곳에 HTTP `POST /infer`로 전달한다. Vision은 수신한 요청 번호, 서비스 이름, 이미지 크기와 SHA-256을 반환하는 시험용 서비스다.

## 전송 방식 선택

노트북을 Pinky와 같은 Wi-Fi에 연결한다. 아래 예시에서 `192.168.4.14`는 노트북 주소, `192.168.4.1`은 Pinky 주소다. 주소나 차량 ID가 다르면 명령의 값을 바꾼다.

```bash
cd /home/sesac/dev_ws/Taxi_Project/amo-ai-test

# ROS 2
bash live_pinky_camera.sh --ros2 192.168.4.14 --frames 30

# 직접 UDP
bash live_pinky_camera.sh --udp 192.168.4.14 --frames 30 --robot-id pinky_de7b
```

두 명령은 **하나씩** 실행한다. 먼저 실행한 카메라 송신이 끝나면 다른 명령을 실행한다. 같은 Compose 프로젝트에서 AI Interface만 해당 방식으로 교체하고 Vision 세 곳을 함께 사용한다. `--frames 30`을 빼면 계속 실행하며 `Ctrl+C`로 촬영을 종료한다. 로그만 확인하려면 `--no-preview`를 붙인다.

두 모드는 모두 5 FPS, 640×480, 180도 보정된 JPEG를 사용한다. 카메라 사진마다 Vision 세 곳을 대상으로 하며 둘 다 차량별로 대기 중인 최신 한 장을 유지한다. 직접 UDP는 미완성 JPEG를 새 프레임이 오거나 조립 기한이 지나면 폐기하고 재전송하지 않는다. 직접 UDP 모드는 Pinky와 AI Interface에서 ROS 2 설치 없이 실행할 수 있다.

## Docker와 Docker Compose

Docker는 프로그램을 **컨테이너**에서 실행한다. Docker Compose는 여러 컨테이너를 **한 프로젝트로 실행하고 관리하는 도구**다. `compose.yaml`은 그 프로젝트의 서비스, 네트워크, 포트를 정하는 설정 파일이다. `Dockerfile`은 컨테이너에 사용할 이미지를 만드는 방법을 정한다.

기본 `compose.yaml`은 ROS 2 Jazzy가 있는 AI Interface를 사용한다. 직접 UDP 모드는 `compose.udp.yaml`을 함께 사용해 ROS 2 구독을 끄고 Python 이미지로 AI Interface를 실행한다. AI Interface는 호스트 네트워크에서 수신하고, 세 Vision에 노트북 내부 주소로 HTTP 연결한다. 직접 UDP 모드의 카메라 수신 포트는 기본 5000이며 노트북의 Wi-Fi 주소에 열린다. ROS 2 모드의 UDP 진단 포트는 노트북 내부의 `127.0.0.1:5000`에 열린다.

| 테스트 작업 ID | 서비스 이름 | 역할 |
| --- | --- | --- |
| — | `ai-interface` | Pinky별 JPEG 수신과 Vision HTTP 전달 |
| 1 | `driving-perception` | 주행 인식 요청 모의 처리 |
| 2 | `traffic-rules` | 교통규칙 인식 요청 모의 처리 |
| 3 | `direction-recognition` | 진행방향 인식 요청 모의 처리 |

## Pinky 한 대로 ROS 2 카메라 확인

노트북을 `pinky_de7b` Wi-Fi에 연결하고 노트북에서 실행한다. 노트북 IP가 달라졌다면 첫 인자를 바꾼다. Pinky 송신기와 AI Interface의 기본 ROS 2 도메인 ID는 37이다.

```bash
cd /home/sesac/dev_ws/Taxi_Project/amo-ai-test
bash live_pinky_camera.sh --ros2 192.168.4.14 --frames 30
```

스크립트가 AI Interface와 Vision 세 곳을 띄우고 Pinky에 SSH로 접속해 카메라를 실행한다. Pinky는 180도 보정된 640×480 JPEG를 5 FPS로 설정해 발행한다. 터미널에 `ROS 2 JPEG sent`가 찍히고 미리보기는 `http://127.0.0.1:18080/preview.mjpg`에서 볼 수 있다. 화면 없이 확인하려면 `--no-preview`를 붙인다. 계속 촬영하려면 `--frames 30`을 빼고, 끝낼 때 `Ctrl+C`를 누른다.

```bash
docker compose logs --tail 40 ai-interface driving-perception traffic-rules direction-recognition
```

AI Interface의 `ROS live received`와 세 Vision의 `POST /infer`에서 같은 `robot`과 `frame`을 확인한다. `ROS Vision confirmed ... ok=True`는 그 사진을 세 Vision이 모두 받았다는 뜻이다.

### Pinky 여러 대를 연결할 때

모든 Pinky와 노트북을 공통 네트워크에 연결한다. AI Interface를 한 번 띄울 때 `AMO_ROBOT_IDS`에 실제 Pinky ID를 쉼표로 구분해 넣고, `AMO_PINKY_IP`에는 해당 장치들의 IP를 세미콜론으로 구분해 넣는다.

```bash
AMO_ROBOT_IDS="$ROBOT_IDS" AMO_PINKY_IP="$PINKY_PEERS" docker compose up -d --build --wait
bash live_pinky_camera.sh "$LAPTOP_IP" --sender-only --robot-id "$ROBOT_ID" --pinky-host "pinky@$PINKY_IP"
```

첫 줄은 공유 AI Interface를 한 번 시작하는 명령이다. 두 번째 줄은 Pinky마다 별도 터미널에서 해당 장치의 ID와 IP를 넣어 실행한다. 각 Pinky는 `/amo/<Pinky ID>/camera/compressed`에 발행한다. ROS 2 Best Effort와 토픽별 큐 깊이 1을 사용한다. AI Interface도 차량별 Vision 대기 사진을 최신 한 장으로 제한하고, 200ms 동안 처리되지 않은 대기 사진을 버린다. 이미 시작된 HTTP 요청은 완료된다.

## 내 PC에서 UDP 진단용 이미지 한 장 보내기

```bash
cd /home/sesac/dev_ws/Taxi_Project/amo-ai-test
docker compose up -d --build
python3 send_image.py /path/to/photo.jpg --all
```

정상이면 `"ok": true`와 `results` 안의 세 서비스 응답이 나온다. 모두 동일한 `frame_id`와 `sha256`을 표시한다. 서비스 한 곳만 시험하려면 `--all`을 `--vision-id 2`처럼 바꾼다. 예시 이미지 경로는 자신의 JPG 또는 PNG 파일 경로로 바꾼다(최대 2 MiB).

```bash
docker compose ps
docker compose logs --tail 15 ai-interface driving-perception traffic-rules direction-recognition
docker compose down
```

`logs`에서 같은 `frame_id`로 Interface의 UDP 수신 및 HTTP 전달과 Vision의 `POST /infer` 수신을 확인한다. 종료할 때만 `down`을 실행한다.

## Pinky 실시간 UDP 미리보기와 Vision 전송

`pinky_de7b` Wi-Fi에 연결하고 기존 Pinky 미리보기 창을 닫는다. 노트북 터미널에서 실행한다.

```bash
cd /home/sesac/dev_ws/Taxi_Project/amo-ai-test
bash live_pinky_camera.sh --udp 192.168.4.14 --robot-id pinky_de7b
```

첫 인자는 노트북의 Wi-Fi IPv4 주소다. 스크립트가 Docker Compose를 준비하고 SSH로 Pinky에 필요한 파일을 복사한 뒤 카메라를 실행한다. Pinky의 카메라는 180도 보정된 JPEG를 초당 5장 촬영한다. 각 JPEG는 UDP로 AI Interface에 전달되며, 조립에 성공한 JPEG가 노트북의 `Pinky Camera (UDP)` 창에 표시된다. 미리보기 주소는 노트북의 [http://127.0.0.1:18080/preview.mjpg](http://127.0.0.1:18080/preview.mjpg)이다.

기본으로 모든 카메라 프레임이 Vision 전달 대상이다. 해당 JPEG는 Pinky의 `/tmp/amo-ai-test/live.jpg`에도 저장되며 다음 Vision 전송 시 덮어쓴다. Vision 전달 대상을 2초에 한 번으로 줄이려면 `bash live_pinky_udp.sh 192.168.4.14 2`처럼 IP 뒤에 간격을 초 단위로 지정한다.

터미널의 `UDP Vision 전송`과 `HTTP 수신 확인`에 같은 프레임 ID가 표시된다. `1(driving-perception)=OK`, `2(traffic-rules)=OK`, `3(direction-recognition)=OK`가 모두 보이면 세 곳이 같은 JPEG를 받았다. 실시간 UDP는 카메라 사진마다 한 번만 송신한다. Pinky ID는 기본으로 기기의 핫스팟 설정에서 읽고, 직접 송신기를 실행할 때 `--robot-id`로 지정할 수도 있다. Interface는 차량별 조립 중인 사진을 한 장만 유지한다. 더 새 사진이 시작되거나 조립 시작 후 200 ms가 지나면 미완성 사진을 정리한다. 조립을 마친 사진의 Vision 대기분도 차량별로 최신 한 장만 유지하며 대기 시간을 200 ms로 제한한다. 이미 시작한 HTTP 요청은 완료까지 실행한다. 수신 로그의 `UDP live received`, `UDP live incomplete`, `Vision frame skipped`는 각각 조립 완료, 조립 중단, Vision 전달 생략을 뜻한다. 현재 Vision은 시험용 수신 확인을 반환한다. 카메라를 멈추려면 실행한 터미널에서 `Ctrl+C`를 누른다.

각 컨테이너의 HTTP 수신을 직접 보려면 별도 터미널에서 실행한다.

```bash
docker compose logs -f --tail 20 ai-interface driving-perception traffic-rules direction-recognition
```

### 직접 UDP로 Pinky 여러 대를 연결할 때

모든 장치를 공통 네트워크에 연결하고 아래 첫 줄을 노트북에서 한 번 실행한다. 그다음 Pinky마다 별도 터미널에서 두 번째 줄을 실행한다. `LAPTOP_IP`에는 노트북의 Wi-Fi IP, `ROBOT_ID`와 `PINKY_IP`에는 해당 차량의 고유 ID와 IP를 넣는다.

```bash
AMO_UDP_BIND="$LAPTOP_IP" docker compose -f compose.yaml -f compose.udp.yaml up -d --build --wait
bash live_pinky_camera.sh --udp "$LAPTOP_IP" --sender-only --robot-id "$ROBOT_ID" --pinky-host "pinky@$PINKY_IP"
```

모든 차량이 같은 AI Interface 주소와 포트로 전송한다. AI Interface 로그에서 `robot=` 값으로 차량별 수신을 확인한다.

### 실시간 시험 로그 저장과 집계

노트북 터미널에서 로그를 저장하면서 실행한다. `Ctrl+C`로 끝낸 뒤 같은 터미널에서 집계한다.

```bash
mkdir -p logs
log="logs/pinky-vision-$(date +%Y%m%d-%H%M%S).log"
bash live_pinky_udp.sh 192.168.4.14 2>&1 | tee -i "$log"
python3 summarize_vision_log.py "$log"
```

집계 기준은 Vision 전송 대상 사진의 프레임 ID다. 세 서비스가 모두 `OK`를 반환하면 사진 한 장 성공으로 센다. `incomplete_image`는 조립 기한을 넘긴 사진이다. `frame_superseded`는 더 새 사진이 도착했고, `frame_expired`는 Vision 대기 시간이 지났음을 뜻한다. 시험을 끝낼 때 결과가 기록되지 않은 사진은 응답 미확인으로 표시한다.

### UDP 사진 전송 시간 측정

노트북과 Pinky를 같은 Wi-Fi에 연결한 뒤 노트북에서 실행한다. 아래 명령은 300장을 보낸 뒤 자동 종료한다. 중간 종료는 `Ctrl+C`다.

```bash
cd /home/sesac/dev_ws/Taxi_Project/amo-ai-test
mkdir -p logs
log=$(mktemp --suffix=.log "logs/pinky-udp-latency-$(date +%Y%m%d-%H%M%S)-XXXXXX")
bash live_pinky_udp.sh 192.168.4.14 --measure-udp --frames 300 2>&1 | tee -i "$log"
python3 summarize_udp_latency.py "$log"
```

`UDP 지연` 로그의 `ms`는 Pinky에서 JPEG의 UDP 전송을 시작한 순간과 AI Interface가 JPEG 조립을 끝낸 순간 사이의 예상 소요 시간이다. 촬영 및 JPEG 생성, 미리보기 렌더링과 Vision HTTP 요청은 이 시간에서 제외한다. 별도의 짧은 UDP 시계 보정 메시지로 두 기기의 단조 시계 차이를 추정하고 실행 중 갱신한다. `clock_error_ms`는 보정 프로브 왕복 시간의 절반으로, 경로 비대칭에 따른 시계 오차 규모를 보여준다. 두 값이 비슷하면 방식 간 작은 차이는 단정하기 어렵다.

실시간 기본 모드는 `phase=first`만 기록한다. 진단용 `--legacy-retry`로 이전 UDP 방식을 명시적으로 실행하면 `phase=after_retry`에 재전송을 시작한 뒤 조립한 사진의 최초 송신부터의 지연이 기록된다. 집계는 지연 중앙값, p95, 최댓값을 표시한다. 측정 응답이 기록되지 않은 프레임은 JPEG 유실과 측정 응답 유실을 이 로그만으로 구분할 수 없다.

## 같은 AI Interface에서 UDP와 ROS 2 비교하기

`compose.yaml`과 `compose.same-interface.yaml`을 함께 사용하면 노트북의 `ai-interface` 컨테이너가 직접 UDP 포트를 열고 ROS 2 `CompressedImage` 토픽을 구독한다. UDP는 조각을 모은 뒤, ROS 2는 JPEG 메시지를 받은 뒤 `Receiver.accept_frame()`에 들어간다. 이 함수에서 JPEG 수신 시각을 기록하고 같은 HTTP 경로로 Vision 세 곳에 전달한다.

아래 두 IP를 실제 주소에 맞춰 노트북에서 실행한다. 기존 UDP 시험과 동시에 띄울 경우 포트가 겹치지 않도록 시험 포트 15153을 사용한다.

```bash
cd /home/sesac/dev_ws/Taxi_Project/amo-ai-test
export AMO_UDP_BIND=192.168.4.14 AMO_PINKY_IP=192.168.4.1 AMO_UDP_PORT=15153
docker compose -p amo-same-interface -f compose.yaml -f compose.same-interface.yaml up -d --build --wait
docker compose -p amo-same-interface -f compose.yaml -f compose.same-interface.yaml logs --no-log-prefix -f ai-interface
```

Pinky에 `ros_camera_benchmark.py`, `stream_camera.py`, `preview_server.py`, `protocol.py`, `send_image.py`, `udp_latency.py`를 복사한다. 아래 두 명령은 복사한 폴더에서 하나씩 실행한다. ROS 2 명령의 `EPOCH_OFFSET`에는 Interface 로그의 `AI Interface ROS camera ready`에 찍힌 `epoch_offset_ns` 값을 넣는다.

```bash
AI_IP=192.168.4.14
python3 stream_camera.py --host "$AI_IP" --port 15153 --measure-udp --vision-interval 0 --frames 1500

source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=37 ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET ROS_STATIC_PEERS="$AI_IP"
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp FASTDDS_BUILTIN_TRANSPORTS=UDPv4
python3 ros_camera_benchmark.py publish --expected-pinky-ssid pinky_de7b --host "$AI_IP" --clock-port 15153 --epoch-offset "$EPOCH_OFFSET" --frames 1500
```

두 시험은 640×480 JPEG를 5 FPS로 보내고 사진마다 Vision 3곳을 대상으로 삼는다. 두 수신 경로는 차량별 최신 대기 사진을 유지하는 같은 Vision 처리 정책을 사용한다. ROS 2 명령의 UDP 시계 보정 포트는 측정에만 사용한다. JPEG는 ROS 2 토픽으로 발행한다. 수신 지연은 AI Interface에서 완성 JPEG를 받은 시점까지로 집계한다. Vision 3곳 전달 결과는 UDP의 `HTTP 수신 확인`, AI Interface의 `HTTP Vision results`와 `ROS Vision confirmed`에서 별도로 확인한다. 직접 UDP는 실시간 사진을 한 번 전송하고 ROS 2는 센서용 Best Effort 설정을 사용한다.

### 네트워크 비교를 여러 Pinky로 실행할 때

노트북과 모든 Pinky를 공통 네트워크에 연결하고 같은 노트북 IP로 보내도록 설정한다. UDP는 각 기기의 고유 `--robot-id` 또는 핫스팟 이름으로 구분한다. ROS 2 시험 송신기는 사진 헤더에 각 기기의 ID를 넣는다. ROS 2에서 고정 피어 목록을 사용하는 경우 Compose가 읽는 `AMO_PINKY_IP`에 장치별 IP를 세미콜론으로 구분해 지정한다.

차량 4대가 각각 5 FPS로 보내면 초당 약 20장이다. 사진마다 Vision 세 곳에 전달할 경우 최대 초당 약 60건의 HTTP 요청이 발생한다. Vision 전달을 시작할 때에는 기다리는 차량에 순서를 배정하며, 처리 중인 사진은 완료까지 둔다. 결과를 비교할 때에는 차량별 수신률, 연속 수신 사이 최대 간격, Vision 전달 생략 건수, 실제 모델이 붙은 환경의 인식 완료 지연을 확인한다.

## 노트북에서 Pinky 카메라 미리보기

노트북을 Pinky와 같은 Wi-Fi에 연결한 뒤 프로젝트 폴더에서 실행한다.

```bash
bash preview_camera.sh pinky@192.168.4.1
```

Pinky의 `rpicam-vid --rotation 180`이 카메라 영상의 방향을 보정하고 노트북의 `ffplay`가 받은 영상을 표시한다. 미리보기는 창을 닫거나 터미널에서 `Ctrl+C`로 종료한다.

## Pinky 사진 10장 전송 시험

미리보기 창을 닫은 뒤 아래 명령을 노트북에서 실행한다. `192.168.4.14`는 노트북의 Wi-Fi IP에 맞게 바꾼다.

```bash
AMO_UDP_BIND=192.168.4.14 docker compose up -d --wait
bash test_pinky_camera.sh 192.168.4.14
```

스크립트가 최신 송신 파일을 Pinky의 `/tmp/amo-ai-test/`에 복사한다. Pinky는 `rpicam-still --rotation 180`으로 방향을 보정해 `live.jpg`에 저장한다. 이 JPEG를 노트북에서 표시하고 UDP로 AI Interface에 전송한다. 각 Vision의 응답에 같은 프레임 ID와 SHA-256이 나오며, 마지막에 Vision 세 곳이 받은 사진 수를 표시한다.

## 다른 기기에서 보낼 때

기본 수신 주소는 PC 내부의 `127.0.0.1:5000`이다. Pinky와 노트북을 같은 네트워크에 연결하고, 노트북의 실제 LAN IP에 수신 포트를 연다. 아래 명령은 노트북에서 실행한다. 두 IP는 각 기기의 실제 주소로 바꾼다.

```bash
AMO_UDP_BIND=<노트북_LAN_IP> docker compose up -d --build
ssh pinky@<Pinky_IP> 'mkdir -p /tmp/amo-ai-test'
scp send_image.py protocol.py pinky@<Pinky_IP>:/tmp/amo-ai-test/
ssh pinky@<Pinky_IP>
```

SSH로 들어간 Pinky에서 사진을 찍고 노트북에 보낸다.

```bash
rpicam-still -n -t 1500 --width 640 --height 480 --rotation 180 -o /tmp/amo-ai-test/pinky.jpg
python3 /tmp/amo-ai-test/send_image.py /tmp/amo-ai-test/pinky.jpg --all --host <노트북_LAN_IP>
```

Pinky 이미지에 `libcamera-still`이 있다면 촬영 명령의 이름을 그걸로 바꾼다.

UDP 테스트 패킷은 `protocol.py`에서 정의한다. 한 이미지에 프레임 ID와 테스트 작업 ID를 붙이고, 각 패킷에 조각 번호와 이미지 전체 길이를 넣는다. `--all`은 테스트 작업 ID 0을 사용한다. Interface는 순서가 바뀌어도 번호로 재조립하고 불완전한 이미지는 Vision에 보내지 않는다. 송신기가 지정하는 작업 ID와 UDP 시험 응답은 이번 연결 시험용 계약이다. 실제 Pinky Camera Streamer의 패킷 포맷과 작업 배정 기준은 팀 명세에 맞춘다.

UDP 조각이 빠져 Interface가 `incomplete_image`를 반환하면 송신기는 같은 사진을 새 프레임 ID로 최대 두 번 더 전송한다. 송신 코드를 수정한 뒤에는 `scp`로 Pinky에 다시 복사해 적용한다.

Vision은 이미지 바이트에 대한 수신 확인만 반환한다. Main 전송과 차량 제어는 이 시험의 범위 밖이다.
