# Pinky Pro 직선 자율주행

PC에서 `./autodrive` 하나로 로컬 검사, 화면 확인, 실차 세션 시작과 기록 분석을 선택한다. 기본 동작은 로컬 검사다. 이 구성은 한 개의 수평 신호등과 두 개의 횡단 정지선이 있는 통제된 직선 구간을 대상으로 한다. 운영 서버의 배차, 충전 승인, 지도 경로, UDP 영상 및 HTTP 추론 서비스와는 별도인 ROS 2 직접 연결 구성이다.

## 로컬 준비와 검사

Ubuntu 24.04, Python 3.12, ROS 2 Jazzy, Fast DDS와 GUI가 있는 PC를 사용한다. 기존 환경은 `PINKY_PYTHON`으로 지정할 수 있다. 기본 순서는 해당 변수, 이 폴더의 `.venv/bin/python`, PATH의 `python3`이다.

```bash
python3 -m venv .venv
.venv/bin/python -m pip install -r requirements.txt
```

신뢰할 수 있는 기존 자산을 로컬 `assets/`에 연결하거나 `--models DIRECTORY`를 지정한다. 가중치, 개별 차량 설정, 환경, 원본 로그와 영상은 Git에서 제외한다.

| 파일 | 용도 |
|---|---|
| `v2-best-epoch-010.pt` | V2 신호등 위치 검출 |
| `signal_thresholds.json` | 등화 밝기 및 밝기 차 기준. 실물의 좌→우 순서는 빨강, 노랑, 초록 |
| `yolov8s-best.pt` | 기존 30/50 표지 검출 |
| `ground_projection_checkerboard.json` | 640×480 카메라 K, 왜곡 계수, 지면 축과 카메라 높이 |

```bash
./autodrive --check
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 .venv/bin/python -B -m pytest -q tests
```

검사는 ROS 메시지와 파이썬 모듈, 모델 클래스, 보정 파일 및 근거리 가시 범위를 확인한다. ROS 노드, SSH 연결, 모터를 시작하지 않는다. 기본 단위 테스트는 ROS launch 플러그인을 사용하지 않는다. 실차 SDK, 장치, 렌즈 장착 위치와 실제 정차 오차는 별도 확인 대상이다.

## 실차용 설치와 단일 실행 진입점

**현장 승인 후에만** 아래 명령을 사용한다. Pinky의 SSH 호스트 키와 공개 키 인증, ROS 2 Jazzy, Python 3.12, `dynamixel_sdk`, `fuser`, 카메라, C1 LiDAR와 모터 UART 접근 권한이 필요하다. 기존 센서가 없을 때는 차량의 `~/amode_vision_preview_20261210/amo_camera_streamer`와 `~/pinky_pro/install/setup.bash`의 `sllidar_ros2`를 사용한다. LiDAR는 `/dev/ttyAMA0`, 모터는 `/dev/ttyAMA4`이다.

환경 변수 `PINKY_HOST`는 SSH 별칭 또는 사용자@호스트, `PC_IP`와 `PINKY_IP`는 서로 통신 가능한 IPv4 주소다. `COURSE_M`는 출발점부터 실측한 안전 주행 한계다. 전용 폴더에 최초 설치하거나 소스 변경 때 동일한 버전을 복사한다. 다른 버전의 Python 파일이 섞이면 시작 전 해시 검사가 실패한다.

```bash
ssh -o StrictHostKeyChecking=yes "${PINKY_HOST:?}" 'mkdir -p ~/amode_pinky_pro'
scp -o StrictHostKeyChecking=yes ./*.py "${PINKY_HOST}:amode_pinky_pro/"
```

이미 실행 중인 카메라만 볼 때는 다음 명령을 사용한다. 이 모드에서는 운전용 토픽을 발행하지 않는다.

```bash
./autodrive --preview --pinky-ip "${PINKY_IP:?}"
```

실차 세션은 PC 터미널 하나에서 시작한다. 차량 충전 상태와 케이블 분리, 첫 정지선 앞 출발 위치, 비상 정지 담당자, 통제된 직선 구간, 실측 주행 한계 및 정차 여유를 확인한다. 기존 주행 노드나 이전 세션을 동시에 사용하지 않는다.

```bash
./autodrive --execute --supervised-clear-course \
  --host "${PINKY_HOST:?}" --pc-ip "${PC_IP:?}" --pinky-ip "${PINKY_IP:?}" \
  --course-m "${COURSE_M:?}" --timeout-s 185 --domain 143 \
  --lamp-roi 300 0 640 170
```

- `--lamp-roi`는 한 신호등만 포함하는 좌상단과 우하단 픽셀 좌표다. `PINKY_CAMERA_ID` 기본값은 `pinky110_preview`다.
- 세션 시간은 센서 준비와 신호 대기를 포함한다. 10–900초 범위에서 현장에 맞춘다. 주행 한계는 0.30–10 m 범위이며 더 많이 주행한 바퀴 기준으로 3.5 cm의 여유를 둔다. 목표 정지 위치는 두 번째 정지선에서 산출한다.
- `READY_FOR_OPERATOR`와 신선한 차선, 신호, 첫 정지선 관측을 확인한 후 Space로 한 번 승인한다. 준비 증거를 잃으면 재승인한다. Esc는 긴급 정지, Q는 종료다. 정지 후 화면은 유지된다. 이미 동작하던 카메라와 LiDAR의 소유권을 가져오지 않는다.
- 시야 불확실, 차선 소실, 목표 재확인이 필요한 경우 `HOLD`로 대기한다. 유효한 근거가 돌아오면 재평가한다. 통신 만료, 이중 발행, 위험한 스캔, 모터 오류, 긴급 정지와 최종 정지는 세션 종료 상태다. 새 주행은 별도 승인해야 한다.

## 모듈과 데이터 흐름

| 파일 | 역할 |
|---|---|
| `autodrive`, `autodrive.py` | ROS 환경, 옵션, 로컬 검사, SSH 세션과 소스 해시 확인 |
| `settings.py`, `contract.py` | 차량 치수, 속도, 제동 상수, 단위, 프레임과 관측 검증 |
| `inference.py`, `pc_perception.py` | V2 검출, 지정 영역 재탐색, 등화 검증과 표지 속도 필터 |
| `geometry.py`, `live_left_lane.py`, `yellow_terminal.py` | 보정 지면 투영, 좌우 관측 경계와 좌측 진행 가능 구간 |
| `white_stop_range.py` | 흰 띠 양쪽 경계 보정, 폭 검사와 중복 제거 |
| `pc_vision.py` | ROS 카메라, 실제 사용 프레임 대조, GUI, 승인, 비상 정지와 녹화 |
| `sensor_launch_support.py`, `inputs.py` | 센서 소유권, 발행자 검증, 촬영 시각과 오도메트리 정렬, 통신 만료 |
| `policy.py` | 정지선 ID, 신호 통과 승인, 감속, 대기, 통과 및 최종 정차 결정 |
| `live_drive_guidance.py` | 좌측 황색선 기준 조향과 전방 가시 거리 제한 |
| `vehicle.py` | 차량 ROS 어댑터, 제어 주기, 명령 실행, 상태와 로그 |
| `ground_lane_drive_ros.py` | LiDAR, 모터 독점 접근, 속도 및 방향 검증, 인코더, 워치독과 정지 검증 |
| `summarize_live_trial.py` | 실측 기록 요약과 속도 그래프 |
| `tests/` | 관측 계약, 판정 경계, 시간 정렬, 단위, 오류 분류 검사 |

`/amo/<id>/camera/compressed`는 `sensor_msgs/CompressedImage`, `/scan`은 `sensor_msgs/LaserScan`이다. `/amo/<id>/autodrive` 아래에서 PC는 `vision`, `operator`를 발행하고 차량은 `status`를 발행한다. 세 토픽은 `std_msgs/String`의 JSON이다. `emergency_stop`은 `std_msgs/Bool`, `odom`은 `nav_msgs/Odometry`다. 차량 호스트의 Unix ns를 촬영 및 피드백 시각으로 사용하고 제어 간격은 단조 시계로 측정한다. 차축 중심의 `<id>/base_footprint` 좌표에서 X는 전방, Y는 좌측이다. 거리는 m, 속도는 m/s, 각속도는 rad/s다.

첫 정지선과 두 번째 정지선은 촬영 시점의 주행 거리와 근접 경계 X를 합산한 위치로 구분한다. 서로 다른 3개 프레임에서 확인하며 두 번째 띠는 실제 폭 25 mm를 기준으로 검증한다. 차체 전단까지 60 mm를 제외한 간격 D에서 50 mm를 뺀 양의 부분이 남은 거리 S다. ETA는 인코더 속도가 0.003 m/s를 초과할 때만 S/v로 계산한다. 지연 0.15초와 감속도 0.075 m/s²를 적용하며 근거리 사각지대 보정은 최대 80 mm다. 표지 30/50은 이 코스에서 각각 0.03/0.05 m/s로 대응하며 기본값은 0.03 m/s다.

빨강 또는 노랑에서 `BRAKE_RED`와 `WAIT_GREEN`을 사용한다. V2 박스 내부의 슬롯 밝기와 별도 색상 판정이 일치하는 초록 3프레임으로 `CROSS_FIRST`를 승인한다. 전단 통과 전 빨강이나 노랑은 승인을 취소한다. 통과 중 기존 등이 화면에서 사라져도 승인을 유지한다. 후단 통과 뒤 `FOLLOW`에서 두 번째 선을 찾고 `BRAKE_SECOND`로 접근한다. 목표 오차 10 mm 이내와 정지 검증을 모두 충족해야 성공을 기록한다.

## 진단과 한계

PC의 `runs/<session>/`에는 원본과 주석을 합친 MP4, `frames.jsonl`, `vehicle_status.jsonl`, `session.json`이 남는다. 영상은 고정 FPS이므로 시간 분석에는 로그의 촬영 시각을 사용한다. 차량은 `~/amode_pinky_pro/runs/<session>/` 아래에 `control.jsonl`과 `sensors.log`를 남긴다. 차량 로그를 PC로 복사한 후 아래 명령으로 같은 폴더에 `summary.json`과 `speed_curve.png`를 생성한다.

```bash
./autodrive --summarize "${CONTROL_JSONL:?}"
```

이 코드는 Git 이력이 없는 2026-12-11 신호 정지 작업본과 기존 차선, 센서 및 추론 모듈에서 이관했다. 과노출된 빨간 LED는 V2가 놓칠 수 있어 정지 판단에만 보조 검출을 사용한다. 가림과 혼동이 있는 장면의 재인식률, 실차 정지 오차, 모터 이상 원인 및 실제 ROS 네트워크 지연은 추가 검증 대상이다. 인코더로 추정한 정차 오차는 독립적인 실측 기록과 구분해야 한다.
