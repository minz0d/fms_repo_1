# UDP 주행 제어 실험

실험 대상은 표지판과 빨간 바닥 관측으로 속도 상한을 바꾸는 제어 코드다. AI Interface와 세 Vision은 [서버 실행 안내](../../../Server/AMOAIServer/udp/README.md)를 따라 별도로 시작한다.

아래 명령으로 실험용 Python 코드에서 공통 통신 모듈과 Vision 바닥 판정 모듈을 가져온다. 저장소 루트에서 실행한다.

```bash
cd experiments/ai_interface/udp
server_root="$(cd ../../../Server/AMOAIServer && pwd)"
export PYTHONPATH="$server_root/udp:$server_root${PYTHONPATH:+:$PYTHONPATH}"
python3 -B -m unittest discover -s tests
```

[프레임별 수신 기록](verification/vision3-http.jsonl)은 녹화 JPEG를 사용한 시험 결과다. `vision/mock_server.py`는 초기 바이트 수신 시험용이다. 모의 서비스 이미지는 저장소 루트에서 `docker build -f experiments/ai_interface/udp/vision/Dockerfile .`로 빌드한다.

## 제어 PC에서 속도 상한 연습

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

1. 기존 실험과 같은 환경변수로 AI Interface 이미지를 다시 빌드해 실행하고, 제어 PC에서 [주행 수신기](../../../Server/AMOAIServer/udp/drive_receiver.py)를 기존 인자로 다시 실행한다. 같은 프레임에서 선택한 표지판의 박스 높이가 HTTP 헤더 `X-Sign-Height-Px`로 전달된다.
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
