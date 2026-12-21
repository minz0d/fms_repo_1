# G-3 모형 교차로 신호등 제어

ESP32 세 대를 Wi‑Fi micro-ROS로 제어하는 장치 시험용 화면입니다. 한국어 화면에서 신호 시간을 편집하고 타임라인을 재생하거나 이동할 수 있습니다. 각 신호등의 연결 상태와 보드가 회신한 출력 상태를 따로 표시합니다. 웹 서버는 실행한 컴퓨터의 루프백 주소에서만 열립니다.

## 신호등과 기본 주기

| 신호등 | 위치와 방향 | 녹색 | 황색 | 전 방향 적색 |
| --- | --- | ---: | ---: | ---: |
| A | 상단 · 오른쪽 → 왼쪽 | 0–10초 | 10–13초 | 13–15초 |
| B | 왼쪽 하단 · 위 → 아래 | 15–25초 | 25–28초 | 28–30초 |
| C | 오른쪽 하단 · 왼쪽 → 오른쪽 | 30–40초 | 40–43초 | 43–45초 |

페이지를 열면 45초 미리보기가 자동으로 시작됩니다. C의 전 방향 적색이 끝나면 A 녹색부터 반복합니다. 시간을 바꾸면 편집한 주기로 반복합니다. 전 방향 적색 2초는 모형 시연값입니다. 차량을 투입하기 전에 앞 차량이 교차로를 완전히 벗어났는지 확인하는 절차가 필요합니다.

사용한 모형 신호등의 공통 단자는 GND입니다. 적색은 GPIO 27, 황색은 GPIO 26, 녹색은 GPIO 25에 연결했습니다. 다음 방향에 녹색 또는 황색을 보내기 전에 현재 녹색 또는 황색인 방향이 적색으로 바뀌었다는 회신을 확인합니다. 개별 명령과 상태는 각각 독립된 토픽을 사용합니다.

| 신호등 | 명령 토픽 | 상태 토픽 |
| --- | --- | --- |
| A | `/esp32_signal_demo/cmd` | `/esp32_signal_demo/state` |
| B | `/esp32_signal_demo/b/cmd` | `/esp32_signal_demo/b/state` |
| C | `/esp32_signal_demo/c/cmd` | `/esp32_signal_demo/c/state` |

메시지는 `std_msgs/msg/String`입니다. 명령은 Reliable, 상태는 Best Effort입니다. 보드의 ROS 도메인은 `71`이며, 컴퓨터는 `domain_bridge.yaml`을 통해 도메인 `34`에서 세 보드를 제어합니다.

## 실행

Ubuntu 24.04, ROS 2 Jazzy, Python 3.12, `ros-jazzy-domain-bridge`, Docker를 사용합니다. 최초 USB 무선 설정에는 NetworkManager와 `pyserial`이 필요합니다. 아래 명령은 이 디렉터리에서 각각 다른 Bash 터미널로 실행합니다.

```bash
docker run --rm --network host --ipc host microros/micro-ros-agent:jazzy udp4 --port 8888
```

```bash
source /opt/ros/jazzy/setup.bash
ros2 run domain_bridge domain_bridge domain_bridge.yaml
```

```bash
source /opt/ros/jazzy/setup.bash
python3 serve.py --domain-id 34
```

같은 컴퓨터의 브라우저에서 `http://127.0.0.1:8766/`을 엽니다. **실물 신호등 연동**은 기본으로 꺼져 있습니다. 수동으로 바꾸려면 각 행의 색상 버튼을 누릅니다. 실물 연동을 켜면 현재 단계를 보드에 보내며, 수동 명령을 내리면 연동 재생이 일시 정지됩니다. 브라우저 탭을 숨기면 재생이 지연될 수 있습니다. 처음 전원을 켰거나 재연결했을 때 출력은 꺼져 있습니다. 실물 연동을 켠 상태에서 타임라인을 이동하거나 재생하면 제어할 신호등의 출력을 켠 뒤 해당 신호를 적용합니다. 화면에서 직접 출력을 끈 경우 다시 제어하려면 출력 켜기 버튼을 누릅니다.

## 보드 펌웨어와 Wi‑Fi 설정

Arduino CLI에서 Espressif ESP32 코어 `2.0.17`과 [micro_ros_arduino v2.0.8-jazzy](https://github.com/micro-ROS/micro_ros_arduino/releases/tag/v2.0.8-jazzy)를 사용합니다. 펌웨어를 올리기 전 USB 포트가 실제 대상 보드에 연결됐는지 하드웨어 번호로 확인합니다. 보드마다 `head` 값을 A는 1, B는 2, C는 3으로 설정해 빌드합니다.

```bash
head=2
port=/dev/ttyUSB0
build_dir="$(mktemp -d)"
arduino-cli compile --fqbn esp32:esp32:esp32 \
  --build-property "compiler.cpp.extra_flags=-DAMODE_SIGNAL_WIFI -DAMODE_SIGNAL_HEAD=${head}" \
  --output-dir "$build_dir" firmware/MicroRosSignal
arduino-cli upload --fqbn esp32:esp32:esp32 --port "$port" \
  --input-dir "$build_dir" firmware/MicroRosSignal
python3 provision_wifi.py --port "$port"
```

설정 도구는 컴퓨터에 저장된 Wi‑Fi 설정과 에이전트 주소를 USB로 보드에 전달합니다. 저장된 설정을 사용할 수 없으면 `--ssid`와 `--agent-ip`를 지정하고 비밀번호를 로컬 터미널에서 입력합니다. ESP32에는 2.4 GHz 네트워크가 필요합니다. 설정이 끝난 뒤 USB 전원만 공급해도 보드가 Wi‑Fi에 연결됩니다. 조작을 위해 컴퓨터의 Agent와 제어 서버를 실행해야 합니다.

지도는 팀의 G-3 최종 도면을 사용합니다. [G-3 최종 맵](https://k8c1.atlassian.net/wiki/spaces/K8C1sesac/pages/30310419)

## 브라우저를 닫아도 반복하려면

앞의 웹 서버를 종료하고 다음 명령으로 전용 서버를 실행합니다. Agent와 도메인 브리지는 계속 필요합니다. 두 터미널에서 같은 임시 토큰을 입력하세요. 토큰은 저장소와 브라우저에 저장하지 않습니다.

첫 번째 터미널에서 다음을 실행합니다.

```bash
source /opt/ros/jazzy/setup.bash
read -rs -p 'Cycle token: ' AMODE_SIGNAL_CYCLE_TOKEN
export AMODE_SIGNAL_CYCLE_TOKEN
python3 serve.py --domain-id 34 --port 8766 --recover-red A B C
```

두 번째 터미널에서 같은 폴더로 이동해 실행합니다.

```bash
read -rs -p 'Cycle token: ' AMODE_SIGNAL_CYCLE_TOKEN
export AMODE_SIGNAL_CYCLE_TOKEN
python3 run_signal_cycle.py
```

서버 순환은 10초 녹색, 3초 황색, 2초 전 방향 적색으로 고정됩니다. 세 보드 모두 적색을 회신해야 시작하며, 연결이 끊어지면 적색 확인부터 다시 시도합니다. 회신 대기만큼 한 주기가 길어질 수 있습니다. 브라우저의 시간 편집은 미리보기에만 적용되며 실물 상태는 각 행의 회신으로 확인합니다.

수동으로 돌아가려면 순환 프로그램을 먼저 Ctrl+C로 종료하고 세 보드의 적색을 확인합니다. 서버도 종료한 뒤 서버 터미널에서 `unset AMODE_SIGNAL_CYCLE_TOKEN`을 실행하고 기본 서버를 다시 시작합니다.

장비 없이 재연결 처리를 확인하려면 이 폴더에서 `python3 -m unittest test_recovery`를 실행합니다.
