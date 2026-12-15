# G-3 모형 교차로 신호등 제어

ESP32 세 대를 Wi‑Fi micro-ROS로 제어하는 장치 시험용 화면입니다. 한국어 화면에서 신호 시간을 편집하고 타임라인을 재생하거나 이동할 수 있습니다. 각 신호등의 연결 상태와 보드가 회신한 출력 상태를 따로 표시합니다. 웹 서버는 실행한 컴퓨터의 루프백 주소에서만 열립니다.

## 신호등과 기본 주기

| 신호등 | 위치와 방향 | 녹색 | 황색 | 전 방향 적색 |
| --- | --- | ---: | ---: | ---: |
| A | 상단 · 오른쪽 → 왼쪽 | 0–10초 | 10–13초 | 13–15초 |
| B | 왼쪽 하단 · 위 → 아래 | 15–25초 | 25–28초 | 28–30초 |
| C | 오른쪽 하단 · 왼쪽 → 오른쪽 | 30–40초 | 40–43초 | 43–45초 |

한 주기는 45초입니다. 전 방향 적색 2초는 모형 시연값입니다. 차량을 투입하기 전에 앞 차량이 교차로를 완전히 벗어났는지 확인하는 절차가 필요합니다.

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

같은 컴퓨터의 브라우저에서 `http://127.0.0.1:8766/`을 엽니다. 처음 전원을 켰거나 재연결했을 때 출력은 꺼져 있습니다. 실물 연동을 켠 상태에서 타임라인을 이동하거나 재생하면 제어할 신호등의 출력을 켠 뒤 해당 신호를 적용합니다. 화면에서 직접 출력을 끈 경우 다시 제어하려면 출력 켜기 버튼을 누릅니다.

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
