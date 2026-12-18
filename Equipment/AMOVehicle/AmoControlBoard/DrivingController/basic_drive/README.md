# 기본 주행 (basic_drive)

강사님이 제안한 기본 자율주행 기능 5가지를 Pinky로 보여 주기 위한 주행 패키지입니다. 구동은 기본 비활성입니다(Pinky 가드가 arm 전에는 모터 명령을 보내지 않음).

## 두 가지 모드

| | 비전 모드 (실제 보드) | 지도 모드 (시뮬레이션) |
|---|---|---|
| 시나리오 | LK, LK5, LS, LK5S, V2R, V2L, V4R, V4L, V5 | F1–F5, T1–T5 |
| 지도·차선 그래프 | **쓰지 않음** | 공유 지도(`maps/amode_map`)의 lanelet 경로·정지선·속도 구역 |
| 무엇을 따라가나 | 카메라가 본 차선(V6), 급커브는 바깥선. 교차로 안 약 0.5 m만 정지선 앞에서 본 차로 방향을 기준으로 odom 회전 경로 | 지도 경로 + 비전 차선으로 위치 보정 |
| 코드 | `lanekeep.py`, `junction.py`, `shift.py`, `lanechoice.py`, `stopline.py`, `edgeline.py` | `brain.py`, `plan.py`, `localize.py`, `speed.py`, `lanechange.py` |
| 신호·표지 | `/amode/signals`(수동 입력 또는 AI Interface PC의 신호등 검출), AI PC의 속도 표지 | 신호 제어기·가상 신호, 지도 속도 구역 |

12/9 피드백(차선 그래프 추종이 아니라 비전 + LiDAR로 주행)에 따라 실제 보드에서는 비전 모드를 씁니다. `brain_node`는 시작할 때 지도를 읽지만, 비전 모드 시나리오는 지도를 쓰지 않는 `LaneKeeper`로 달립니다(`drivers.py`). 이 문서의 "노드"는 ROS 노드(`brain_node`, `stopline_node` 등)를 뜻하며 지도 그래프의 노드가 아닙니다.

## 기본 주행 5가지: 지금 어디까지 되나 (2026-12-11)

| # | 기능 | 비전 모드, 실차 | 지도 모드, 시뮬레이션 |
|---|---|---|---|
| 1 | 차선 중앙 유지 | **성공**: 직선 0.1 m/s, 급커브 0.06 m/s(LK5S) | 통과(F1) |
| 2 | 정지선, 우회전, 좌회전 | 정지선 정지 **성공**(LK5S). 교차로 좌회전 **성공**(V2L, 12/11 영상). 우회전(V2R)은 아직 | 통과(F2, T2R, T2L) |
| 3 | 신호, 표지판 구분 | 수동 신호 입력으로 정지·출발 가능. 카메라 신호등·속도 표지(AI PC 연동)는 코드만 있고 실차 전 | 통과(F3, T3) |
| 4 | 차선 변경 | 시뮬레이션 통과(V4R, V4L, 시드 16개씩). 실차 전 | 통과(F4, T4R, T4L) |
| 5 | 앞뒤 차량이 있을 때 차선 변경 | 시뮬레이션 통과(V5, 시드 16개). 실차 전 | 통과(F5, T5) |

비전 모드의 4·5번 실차 시험에는 2차로 직선(T4 테이프 도로 또는 보드의 2차로 구간)과 LiDAR(`/scan`)가 필요합니다.

## 지도 모드: 기본 주행 5가지 구현

아래 표는 지도 모드(시뮬레이션) 설명입니다. 지도는 G-3(`amode-g3` 1.0.0, T자 신호 교차로와 외곽 3면 2차로)입니다. 주차칸과 카고 하차 마당은 지도에 없고(별도 판에서 시연), 차량 대기소 진입(DIN)과 진출(DOUT) 시나리오가 추가됐습니다. 서·북·동 도로가 순환로로 합류하는 곳의 양보선(신호 없는 정지선)에서는 신호 방식과 관계없이 멈췄다가 1.5초 뒤 출발합니다. 합류 차로의 차량을 보고 기다리는 판단은 아직 없습니다.

| # | 기능 | 어떻게 | 시나리오 |
|---|---|---|---|
| 1 | 차선 중앙 유지 | 비전 차선 중심을 곡률 피드포워드 + 횡오차·방향 오차 제어로 추종 | F1 바깥 차로 한 바퀴 |
| 2 | 정지선, 우회전, 좌회전 | 지도 경로가 교차로 동작 lanelet을 지나고, 정지선 앞 범퍼 30 mm에서 정지 | F2 북쪽 진입 → 우회전, 한 바퀴 → 좌회전 |
| 3 | 신호, 표지판 구분 | 신호: 신호 상태(관제·신호 제어기)를 정지선 규칙에 적용, 황색은 못 서면 통과. 표지판: 지도 속도 구역(어린이 보호구역 30 → 0.06 m/s, 50 → 0.10 m/s), 표지 전에 감속 | F3 보호구역 → 서쪽 신호 직진 |
| 4 | 차선 변경 | 지도 경로의 차선 변경을 0.15 m 일찍 시작하는 0.45 m 부드러운 곡선으로(직선에서 반경 0.18 m 이상, 모퉁이 직후 0.13 m 이상), 옆 차로가 비었을 때만 | F4 서쪽 변 좌측, 위쪽 변 우측 변경 |
| 5 | 앞뒤 차량이 있을 때 차선 변경 | 앞차가 느리면 0.28 m 떨어져 대기, LiDAR로 옆 차로 뒤 0.5 m ~ 앞 0.35 m가 빌 때 추월, 원래 차로로 복귀 | F5 정차 차량 추월, 옆 차로 차량 통과 후 |

## 구조

```
Pinky (도메인 30~33)                       노트북 (같은 도메인, 비전 팀 이미지)
 카메라 노드 ─ /camera/image_raw/compressed
  └ camera_sender ── UDP JPEG (재전송 없음) ──▶ camera_receiver ─▶ /pinky_N/camera/image_raw
                                                 V6 lane_perception ─▶ local_path
 /odom, /scan ───────────── DDS ───────────────▶ brain_node (차선 + 지도 + LiDAR + 신호)
 pinky_guard ◀── /amode/cmd_vel ──────────────── brain_node
  └▶ /cmd_vel (arm, 0.5 s 무명령 정지, 전방 근접 정지, 속도 제한)
                                                 brain_node ─▶ /pinky_N/v6/planning/approved_odom_route
 관제 ──── /amode/mission, /amode/signals ─────▶ brain_node ─▶ /amode/drive_status
  └ camera_sender ── UDP AMO2 ──▶ AI Interface PC ── HTTP /vision/results ──▶ vision_bridge
                                                 vision_bridge ─▶ /amode/signals, /amode/speed_sign
```

V6의 `path_controller`, `motor_guard`는 쓰지 않습니다(`start_path_controller:=false`). 주행 판단은 `brain_node`가 하고, 관제는 임무(경로, 정지·재개, 통제 차로)와 신호만 보냅니다.

| 모듈 | 내용 |
|---|---|
| `geometry.py` | 2D 자세 연산, 폴리라인(부호 있는 투영, 곡률) |
| `plan.py` | 경로 → 주행 경로: 차선 변경 곡선, 정지선 위치, 속도 구역, 지도 유도 구간 |
| `mission.py` | 진행 거리, 재경로(지금 차선 변경, 변경 미루기, 통제 차로) |
| `localize.py` | 지도↔odom 변환. 시작 위치 고정 후 비전 차선으로 횡·방향 보정, 굽은 곳에서 진행 방향 보정(지도 매칭) |
| `speed.py` | 속도 상한: 구역·표지, 곡선, 정지선·신호, 앞차 |
| `lanechange.py` | 차선 변경 시점과 옆 차로 확인, 추월 |
| `follow.py` | 경로 추종 제어, 감속 곡선 |
| `brain.py` | 위를 묶어 한 주기 입력 → 속도 명령 (ROS 없음) |
| `frames.py` | UDP 카메라 프레임 형식, 재조립, 시계 차이 측정 |
| `vision_link.py` | AI Interface PC로 보내는 AMO2 프레임, 받은 결과 → 신호등 색·속도 표지 |
| `ros/` | `brain_node`, `camera_receiver`·`vision_bridge`(노트북), `camera_sender`, `pinky_guard`(Pinky) |
| `sim/` | 시뮬레이터, 5개 시나리오 검사, 그림 |

어디서 비전 대신 지도를 따라가나: 교차로 안, 순환로 연결 회전, 차선 변경 앞뒤 0.08 m. 이 구간은 유도선이 겹쳐 차선 인식이 다른 선을 잡을 수 있어서입니다. 비전 차선이 0.4 s 넘게 끊기면 지도로 따라가며 속도를 60 %로 줄입니다.

## 실행

### 시뮬레이션 (이 PC, ROS 불필요)

```sh
cd Equipment/AMOVehicle/AmoControlBoard/DrivingController/basic_drive
PYTHONPATH=.:../../../../../maps python3 -m amode_drive.sim.run            # 5개 요약
PYTHONPATH=.:../../../../../maps python3 -m amode_drive.sim.run F5 --plot /tmp/f5.png
```

그림은 matplotlib이 필요합니다. 결과 그림은 저장소에 넣지 않습니다.

### 실차 (시뮬레이션과 따로 기록)

1. 두 기기 시계 맞추기: 노트북과 Pinky 모두 `chrony` (영상 시각을 odom과 맞추기 위해 필수).
2. Pinky: 기본 bringup(카메라, LiDAR, EKF odom)을 켠 뒤

   ```sh
   scripts/pinky.sh <노트북 IP> 1
   ```

3. 노트북: 로봇별 640×480 보정 파일로

   ```sh
   scripts/laptop.sh 30 ~/calib/pinky_1.yaml F1
   ```

   시나리오를 비우면(`none`) 시작 명령을 기다립니다.
4. 로봇을 시나리오 첫 지점(아래 표)에 차로 방향으로 놓고, 준비되면 arm:

   ```sh
   ros2 topic pub --once /amode/arm std_msgs/msg/Bool "{data: true}"
   ```

| 시나리오 | 시작 lanelet, 거리 | 비고 |
|---|---|---|
| F1 | `left_out_b` 0.10 m | 신호 없음 |
| F2 | `top_in_a` 0.05 m | 신호 사용 |
| F3 | `bottom_a` 0.05 m | 신호 사용 |
| F4 | `left_in_b` 0.05 m | 신호 없음 |
| F5 | `top_out_a` 0.05 m | 다른 차량 3대(정차, 옆 차로 통과, 뒤 따라옴) |

임무 명령(관제 또는 사람):

```sh
ros2 topic pub --once /amode/mission std_msgs/msg/String '{data: "{\"cmd\": \"start\", \"scenario\": \"F2\"}"}'
ros2 topic pub --once /amode/mission std_msgs/msg/String '{data: "{\"cmd\": \"stop\"}"}'
ros2 topic pub --once /amode/mission std_msgs/msg/String '{data: "{\"cmd\": \"resume\"}"}'
```

`start`는 `"stops": [["lane", m], ...]`로 임의 경로도 받고, `close`는 통제 차로를 피해 다시 경로를 짭니다. `stop`은 정지하고 V6 비상 정지도 올립니다.

신호 입력: `/amode/signals`(std_msgs/String)에 `{"phase": "EAST_GREEN"}`, `{"heads": {"TL-W": "RED"}}`, 또는 관제 `signal_latest` 기록을 넣습니다. 3 s 넘게 신호가 없으면(`signals:=auto`) 정지선에서 멈췄다 1.5 s 뒤 출발합니다. `signals:=sim`은 노트북 안의 가상 신호(북 12 s, 황 3 s, 전적 2 s, 동 12 s)를 씁니다.

상태 확인: `ros2 topic echo /amode/drive_status`, `ros2 topic echo /amode/guard_status`.

## 지도 없이 보이는 선으로 주행 (LK, LK5, LS)

실제 보드는 지도와 치수가 조금씩 다릅니다. 지도 위치를 믿지 않고 카메라가 본 차선 중앙선을 바로 따라가는 모드입니다(`amode_drive/lanekeep.py`). 카메라가 로봇 앞 0.2 m부터 보므로, 최근 2초 동안 본 선을 odom 좌표에 기억해 로봇 바로 앞을 채웁니다. 굽은 정도도 본 선에서 구합니다.

| 시나리오 | 동작 |
|---|---|
| LK | 1.5 m 차선 유지 후 정지 |
| LK5 | 5 m 차선 유지 후 정지 |
| LS | 차선 유지, 처음 보이는 정지선 앞(범퍼–정지선 30 mm)에서 정지 |
| LK5S | LK5처럼 코너를 지나 차선 유지, 처음 보이는 정지선 앞에서 정지(교차로에 들어가지 않음) |
| V2R, V2L | 차선 유지 후 정지선에서 신호에 따라 정지·출발, 우회전 또는 좌회전 후 출구 차로 0.4 m(아래) |
| V4R, V4L | 2차로에서 0.3 m 간 뒤 오른쪽·왼쪽 차로로 변경, 모두 1.3 m(아래) |
| V5 | 앞에 선 차(상자) 뒤에서 기다렸다가, 옆 차로 차량이 지나간 뒤 오른쪽으로 추월, 모두 1.0 m(아래) |

선이 0.6 s 이상 안 보이면 멈춥니다(교차로 안 등). 정지선은 `stopline_node`가 카메라 영상에서 찾습니다(`amode_drive/stopline.py`). 차로를 가로지르는 넓은 흰 띠 가운데 바닥 두께 2~8 cm인 것만 정지선으로 보고, 보정 파일로 바닥 위 거리를 구해 `/amode/stop_line`(odom 좌표)으로 냅니다. 찾은 띠는 `/pinky_1/amode/stop_line_debug`로 볼 수 있습니다.

급한 코너에서는 낮은 카메라가 안쪽 선을 놓쳐 비전 스택이 차선을 못 내거나, 바깥선과 판 가장자리를 짝지어 도로 밖을 중심으로 냅니다. 그래서 같은 노드가 바깥 차선(어두운 도로 바로 위의 흰 선)을 따로 찾아, 로봇 쪽으로 반 차로(80 mm) 옮긴 선을 차선 중심 추정으로 `/amode/edge_line`에 냅니다(`amode_drive/edgeline.py`). 차선 유지는 비전 스택을 따르다가 차선을 잃으면 이 바깥선 추정으로 바꾸고, 두 중심이 50 mm 안에서 3번 연속 맞을 때 다시 비전 스택으로 돌아갑니다(`amode_drive/lanechoice.py`). 디버그 영상에 바깥선은 파란 점, 중심 추정은 노란 점으로 보입니다. `drive_status`의 `src`가 `vision`/`edge`/`none` 중 지금 따르는 입력입니다.

```sh
scripts/laptop.sh 30 ~/calib/pinky_de7b.yaml LK
scripts/laptop.sh 30 ~/calib/pinky_de7b.yaml LS
```

### 교차로: 신호에 따라 정지·출발, 우회전·좌회전 (V2R, V2L)

교차로 안에는 따라갈 차선이 없으므로(유도 점선뿐) 지도 없이 이렇게 지납니다(`amode_drive/junction.py`).

| 단계 | 동작 |
|---|---|
| 접근 | 차선 유지. 정지선이 바닥에 고정된 채 3번 보이면 확정 |
| 정지선 | 신호 `TL-W`가 적색·모름이면 범퍼–정지선 30 mm에서 정지, 녹색이면 서지 않고 진입, 황색은 못 서는 거리일 때만 진입. 신호가 3 s 넘게 없으면(`signals:=auto`) 멈췄다 1.5 s 뒤 출발 |
| 회전 | 정지선 직전까지 따라온 차로 중심(위치, 0.16 m 구간 방향의 평균)에서 odom 경로를 만듦: 정지선 너머 `lead_m` 직진, 반경 `radius` 사분원, 직진 |
| 출구 | 55° 이상 돌았고 카메라가 본 차선이 회전 경로에서 70 mm·30° 안이면 차선 유지로 넘김. 0.4 m 더 가서 정지 |

회전 치수는 보드 위에서 찍은 사진으로 잰 값입니다(`TURNS`). 좌회전은 좌회전 차로에서 교차 도로의 가까운 차로로(반경 0.33 m, 정지선 너머 60 mm부터), 우회전은 우회전 차로에서 연석 모서리를 돌아(반경 0.20 m, 50 mm부터) 갑니다. 출발 위치는 각각 좌회전·우회전 차로 가운데, 정지선 0.4 m 이상 앞입니다.

```sh
scripts/laptop.sh 30 ~/calib/pinky_de7b.yaml V2R signals:=signal   # 신호를 기다림
scripts/laptop.sh 30 ~/calib/pinky_de7b.yaml V2L                   # 신호 없으면 정지 후 출발
ros2 topic pub -r 2 /amode/signals std_msgs/msg/String '{data: "{\"heads\": {\"TL-W\": \"RED\"}}"}'
```

`drive_status`의 `state`는 정지선 대기 중 `line`, 회전 중 `turn`(또는 속도를 정한 제한), `src`는 회전 중 `turn`입니다.

### 차선 변경과 추월 (V4R, V4L, V5)

카메라는 지금 달리는 차선만 봅니다. 옆 차로는 그 차선을 차로 폭(195 mm)만큼 옆으로 옮긴 것으로 봅니다(보드의 차로는 나란함). 코드는 `amode_drive/shift.py`입니다.

| 단계 | 동작 |
|---|---|
| 앞차 | LiDAR로 차선 위 0.6 m 안의 차량까지 거리를 재고, 범퍼 간격 0.10 m에서 정지. 추월할 수 있으면(옆 차로가 있고 앞차가 느리면) 0.36 m 뒤에서 기다림. 앞차 속도는 0.6 s 동안의 간격 변화로 계산(한 번의 스캔 잡음으로 판단하지 않게). 굽은 곳에서는 보이는 차선 안만 봄(코너 너머 벽을 차로 오인하지 않게) |
| 판단 | 계획된 변경(시나리오의 `changes`, 관제 명령)이나, 0.025 m/s보다 느린 앞차 뒤에서 1 s 기다렸을 때 추월. 직선(곡률 1.2 1/m 이하)이고 정지선이 안 보일 때만 |
| 옆 차로 확인 | LiDAR로 로봇 뒤 0.5 m ~ 앞 0.35 m, 내 차선에서 60 mm ~ 1.5차로 떨어진 곳에 아무것도 없을 때만 변경. LiDAR가 없으면 변경하지 않음 |
| 변경 | 지금 따르는 차로 중심(여러 프레임으로 다듬은 방향)에서 odom 경로: 30 mm 직진 → 0.45 m(추월은 0.40 m) 동안 부드럽게 옆 차로로 → 직진. 경로 위에 차가 있으면 멈춤 |
| 복귀 | 변경 곡선을 다 지나고 카메라가 본 새 차선이 경로에서 40 mm·15° 안이면 차선 유지로 넘김 |

어느 쪽에 차로가 있는지는 로봇이 알 수 없으므로 시나리오가 정합니다: `changes=((0.3, 'right'),)`는 0.3 m 뒤 오른쪽으로 변경, `room=(0, 1)`은 왼쪽 0개·오른쪽 1개 차로가 있어 추월은 오른쪽으로. 변경하면 남은 차로 수도 바뀝니다(오른쪽으로 옮기면 왼쪽에 1개).

```sh
scripts/laptop.sh 30 ~/calib/pinky_de7b.yaml V4R            # 0.3 m 뒤 오른쪽 차로로
scripts/laptop.sh 30 ~/calib/pinky_de7b.yaml V5             # 앞 상자 추월
ros2 topic pub --once /amode/mission std_msgs/msg/String '{data: "{\"cmd\": \"change\", \"side\": \"left\"}"}'   # 지금 왼쪽으로(빌 때)
```

시뮬레이션(simulated, 테스트 도로 T4, 시드 16개씩): V4R·V4L 32/32, V5 16/16 통과. 차선 유지 횡오차 13 mm 이하, 변경 직후 0.15 m 안정 구간 28 mm 이하, 다른 차량과 중심 거리 0.17 m 이상. 실차 주행은 아직 하지 않았습니다.

실차에서 확인할 것:
- LiDAR 장착 방향(`scan_yaw`)이 맞아야 앞차·옆 차로 판단이 맞습니다. `ros2 topic echo /amode/drive_status`의 `caps.vehicle`로 앞차를 잡는지 먼저 봅니다.
- 2차로 직선에서 바깥선 추정(`edge_line`)은 바깥 차로 중심을 내므로, 안쪽 차로를 달릴 때 비전 스택이 차선을 잃으면 바깥 차로로 끌릴 수 있습니다.
- 상자를 차량으로 쓸 때는 LiDAR 높이까지 오는 크기여야 합니다.

### 신호등·속도 표지를 AI Interface PC에서 받기

실제 보드의 신호등(ESP32)은 혼자 돌아 네트워크로 상태를 알려 주지 않습니다. 그래서 비전 팀의 AI Interface PC(`experiments/ai_interface/udp`)가 카메라 영상에서 신호등 색과 속도 표지를 찾고, 결과를 주행 노트북에 HTTP로 보냅니다.

- 카메라는 한 프로그램만 열 수 있으므로 Pinky의 `camera_sender`가 같은 프레임을 노트북(UDP 47000, 자체 형식)과 AI PC(UDP 5002, AMO2 형식, 초당 10장까지)에 함께 보냅니다. AI PC의 `run.sh --sender-only`는 쓰지 않습니다.
- 로봇 이름은 `pinky_<차량 번호>`(예: `pinky_1`)로 AI PC에 갑니다.
- 노트북의 `vision_bridge`가 `http://<노트북>:8080/vision/results`로 결과(`amo.vision-results.v1`)를 받습니다(`amode_drive/vision_link.py`).

| 결과 | 주행에 쓰는 방식 |
|---|---|
| `traffic_lights` | 차량 신호등(`vehicle_signal`) 중 상자가 가장 큰(가까운) 것의 색을 신호 `TL-W`로 `/amode/signals`에 5 Hz로 냄. 적색·황색은 바로, 녹색은 2번 연속 보여야 바꿈(오검출 한 번에 출발하지 않게). 1 s 동안 신호등이 안 보이면 내지 않음 |
| `speed_signs` | 30 → 0.06 m/s, 50 → 0.10 m/s(지도 속도 구역과 같은 값)를 `/amode/speed_sign`으로 냄. 차선 유지는 다음 표지나 다음 임무까지 이 속도를 넘지 않음 |
| `lane` | 쓰지 않음(차선은 이 노트북의 V6가 봄) |

신호를 꼭 지켜야 하는 시험은 `signals:=signal`로 실행합니다. 그러면 신호등이 안 보일 때 정지선에서 계속 기다립니다. 기본값 `auto`는 신호가 3 s 넘게 없으면 멈췄다 1.5 s 뒤 출발합니다.

상태 확인: `curl http://<노트북>:8080/health` 또는 `ros2 topic echo /amode/vision_status`(받은 결과 수, 마지막 신호등·표지, 결과 나이). 끄려면 `ai_results:=false`.

## 관제 연결: 차량 에이전트 (KC-152)

`amode_drive/ros/vehicle_agent.py`는 관제(Main Control)의 명령을 주행 브레인 미션으로 바꾸고, 브레인이 한 일을 관제에 보고한다.
메시지는 [interfaces/amo_msgs](../../../../../interfaces/amo_msgs/README.md)를 따른다. 동작 규칙은 `amode_drive/vehicle_agent.py`(ROS 없음)에 있고 단위 테스트가 있다.

| 관제 명령 | 브레인에 보내는 것 | 관제에 보고하는 것 |
| --- | --- | --- |
| `MOVE_TO` 장소 | `{"cmd": "start", "name": "cmd-<id>", "stops": [[출발 차로, s], …관제 경로의 점들…, [도착 차로, s]]}` | 접수, 상태 변경, 출발. 브레인이 이 미션에서 `arrived`를 내면 도착, 완료 (대기소면 `CHARGING`) |
| `APPLY_ROUTE` (관제가 다른 차량을 피해 다시 계획) | 같은 이름의 미션을 새 경로의 점들로 다시 `start` (지금 위치부터) | 접수, `ROUTE_APPLIED`, 완료(`applied_revision_no`). 수행 중인 `MOVE_TO`가 아니면 `REJECTED NO_DRIVE` |
| `STOP` / `RESUME` | `{"cmd": "stop"}` / `{"cmd": "resume"}` | 정지 / 재개 |
| `ENTER_WAIT` | 없음 | 상태 변경 (탑승 대기 등) |

- 출발 위치: 브레인이 지도 위치를 잡은 뒤에는 drive status의 `map_pose`, 그 전에는 시작 장소(`at_place`)나 마지막 도착 장소. 대기칸 D1–D4는 대기소 통로(`DEPOT`)로 본다.
- 배터리: `battery_topic`(Pinky bringup의 `/battery/voltage`는 std_msgs/Float32 전압, 그 밖은 sensor_msgs/BatteryState; 6.8 V = 0 %, 7.6 V = 100 %) 또는 시험용 `battery_fixed_pct`. 둘 다 없으면 NaN을 보내고, 관제는 배터리를 모르는 차량에 배차하지 않는다.
- 관제가 보낸 명령은 이전 연결 세대, 이미 처리한 번호, 유효 시각이 지난 것이면 실행하지 않는다.
- 관제 경로(`route_lanes`/`route_s`)는 갈림길·차선 변경·목적지 같은 선택 지점만 담는다. 에이전트는 지금 있는 차로 뒤의 점은 버리고 앞의 점만 브레인에 넘기므로,
  브레인이 미션을 잃어 다시 시작할 때도 지난 점으로 돌아가지 않는다. 지도에 없는 차로가 섞인 경로는 무시하고 목적지만 보낸다.
  브레인의 자체 `close`(차로 폐쇄 회피)는 관제가 찍은 점을 건너뛸 수 없다 — 관제가 `APPLY_ROUTE`로 풀어 주어야 한다(2026-12-15 기준 알려진 제약).

실행 (Pinky의 도메인, `amo_msgs`를 빌드해 `source`한 터미널, 브레인과 같은 PC):

```bash
source /opt/ros/jazzy/setup.bash && source ~/amo_ws/install/setup.bash
export ROS_DOMAIN_ID=30
export PYTHONPATH=~/fms_repo_1/Equipment/AMOVehicle/AmoControlBoard/DrivingController/basic_drive:~/fms_repo_1/maps:$PYTHONPATH
python3 -m amode_drive.ros.vehicle_agent --ros-args -p vehicle_no:=PINKY-01 -p at_place:=D1 -p battery_topic:=/battery/voltage
```

확인 결과 (2026-12-15, 시뮬레이션만): 에이전트 단위 테스트 16개 통과(관제 경로 4개 포함). 관제 경로의 점들로 만든 미션은 지도 모드 브레인에서 관제가 계획한 길이와 같은 경로가 된다(S9→S2, 우회 포함).
확인 결과 (2026-12-14, 시뮬레이션만): 관제의 ROS 링크와 이 에이전트를 메모리 버스로 이어 택시 운행 한 번(대기소 → S8 픽업 → S2 → 대기소)이 모든 보고 `APPLIED`로 끝났다(브레인 도착은 손으로 넣음).
같은 세 미션을 지도 모드 시뮬레이터로 돌리면 셋 다 도착하지만, **대기소 통로 끝에서 출발할 때 최대 228 mm 벗어난다.** 통로 끝에서 제자리로 돌아서는 동작이 브레인에 없어서다. 실차에서는 대기소에서 출발하기 전에 로봇을 출구 방향으로 돌려 두어야 한다.
실제 ROS 위 실행과 실차 주행은 아직 하지 않았다.

## 노트북 세 대 기본 확인 (Pinky 1대)

| 장비 | 하는 일 | 실행 |
|---|---|---|
| Pinky | bringup, `pinky_guard`, 카메라 송신(노트북 + AI PC) | `scripts/pinky.sh <주행 노트북 IP> 1 <AI PC IP>` |
| 주행 노트북 | V6 차선, 정지선, `brain_node`, `vision_bridge`(8080) | `scripts/laptop.sh 30 ~/calib/<로봇>.yaml LS signals:=signal` |
| AI Interface PC | 신호등·속도 표지 검출, 결과를 주행 노트북에 POST | 아래 |
| 관제 노트북 | Main Control + FMS 화면, ROS 토픽 확인 | 아래 |

모두 같은 Wi‑Fi(예: Pinky 핫스팟)에 붙이고 `ROS_DOMAIN_ID=30`을 씁니다. 주행 노트북은 8080/TCP, AI PC는 5002/UDP를 방화벽에서 열어 둡니다.

AI Interface PC(비전 팀 안내대로 모델 준비 후):

```sh
export AMO_UDP_BIND=<AI PC IP> AMO_UDP_PORT=5002
export AMO_DRIVING_HTTP_URL=http://<주행 노트북 IP>:8080/vision/results
docker compose -f compose.yaml -f compose.traffic.yaml up -d --build --wait
# 미리보기 http://127.0.0.1:18082/
```

관제 노트북: Main Control(`Service/AMOMainServer/AmoMainControlService`)과 FMS(`UI/MainControllerPC/AMOAdmin`)는 아직 실제 Pinky와 연결되지 않습니다(ROS 차량 연동은 다음 단계). 지금은 시뮬레이션 모드로 화면을 띄우고, 실제 차량은 같은 도메인의 토픽으로 봅니다.

```sh
export ROS_DOMAIN_ID=30
ros2 topic echo /amode/drive_status      # 주행 상태
ros2 topic echo /amode/vision_status     # AI PC 결과 수신
ros2 topic echo /amode/signals           # 신호등 → 신호
ros2 topic pub --once /amode/arm std_msgs/msg/Bool "{data: true}"   # 출발 허용
```

확인 순서(모터는 마지막에만):

1. Pinky 로그에 `frames sent to ...; N to AI PC ...`가 5초마다 늘어남.
2. AI PC 미리보기에 Pinky 영상, 로그에 `Driving HTTP acknowledged`.
3. 주행 노트북 `/health`의 `ok`가 늘고, 신호등을 카메라에 비추면 `signal`이 `RED`/`GREEN`으로 바뀜.
4. 관제 노트북에서 위 토픽이 보임.
5. 바퀴를 띄우거나 출발 위치에 놓고 arm → 정지선에서 적색이면 정지, 녹색이면 출발.

시뮬레이션(simulated, 도로 `X`, 시드 8개): V2R은 적색 도착 → 정지(범퍼–정지선 8~51 mm) → 녹색에 우회전, V2L은 녹색 도착 → 서지 않고 좌회전, 16/16 통과. 교차로 안 횡오차 38 mm 이하, 출구 차로 24 mm 이하. 신호가 없을 때는 1.5 s 정지 후 출발을 따로 확인했습니다.

실차(physical, de7b, 12/11): V2L 좌회전으로 교차로 안의 유도 점선들을 가로질러 출구 차로에 들어가는 것을 영상으로 확인했습니다. 회전 중에는 바닥 선을 따라가지 않으므로 교차하는 점선에 영향을 받지 않습니다. 우회전(V2R)과 신호 연동 정지·출발은 아직 실차로 하지 않았습니다.

## 테스트 도로 (맵 인쇄 전 실차 시험)

맵 인쇄 전에 기능마다 테이프로 간단한 도로를 만들어 시험합니다. 도로마다 작은 지도가 코드에 있습니다(`amode_drive/testroads.py`). 시나리오 이름(T1 등)으로 시작하면 그 도로의 지도를 씁니다. 차로 폭 195 mm, 실선 20 mm, 점선 15 mm(선 45 · 틈 40), 정지선 25 mm.

| 도로 | 테이프 | 시나리오 (기능) |
|---|---|---|
| T1 | 실선 두 줄: 직선 0.8 m → 오른쪽 굽은 길(차로 중심 반경 0.4 m) → 직선 0.7 m | T1 차선 유지 (1) |
| T2 | 진입 0.6 m 끝에 정지선, 그 너머 우회전(반경 0.25 m)·좌회전(0.45 m) 유도 점선과 출구 0.35 m | T2R 정지 후 우회전, T2L 정지 후 좌회전 (2) |
| T3 | 실선 두 줄 1.2 m 끝에 정지선. 0.3 m에 30 표지, 0.9 m에 50 표지 | T3 30 구간 감속, 적색 정지 (3) |
| T4 | 실선 · 점선 · 실선 1.6 m (2차로) | T4R 오른쪽 변경, T4L 왼쪽 변경 (4), T5 정차 상자 + 옆 차로 차량 (5) |

T5는 위 차로 0.95 m 지점에 상자(정차 차량, LiDAR 높이까지 오는 15 × 12 cm 정도)를 두고, 아래 차로에는 다른 Pinky나 상자를 로봇 옆·뒤에서 천천히(0.04 m/s 정도) 지나가게 합니다. 로봇은 옆 차로가 빌 때까지 기다렸다가 바꿉니다. T2·T3 신호는 `signals:=sim`(노트북 가상 신호)이나 `/amode/signals` 수동 입력을 씁니다. 이 도로들의 표지판은 지도에 들어 있습니다(카메라 표지 인식은 위 AI Interface PC 연동).

```sh
scripts/laptop.sh 30 ~/calib/pinky_1.yaml T1
scripts/laptop.sh 30 ~/calib/pinky_1.yaml T2R signals:=sim
```

로봇은 안내도의 화살표 자리(차로 가운데, 시작선에서 50 mm 앞)에 차로 방향으로 놓습니다.

| 시나리오 | 시뮬레이션 (4회) | 확인한 것 |
|---|---|---|
| T1 | 4/4 | 24 s, 횡오차 9 mm 이하 |
| T2R, T2L | 4/4 | 적색 정지(범퍼–정지선 30~31 mm) 후 우회전·좌회전 |
| T3 | 4/4 | 30 구간 최고 0.060 m/s, 적색 정지 48~49 mm |
| T4R, T4L | 4/4 | 차선 변경 1회, 횡오차 22 mm 이하 |
| T5 | 4/4 | 옆 차로 차량 통과까지 대기 후 변경, 다른 차량과 중심 거리 0.188 m 이상 |

## 전 구간 시뮬레이션 (simulated, 2026-12-15, G-3 amode-g3 1.0.0)

관제가 보내는 경로 점(`amode_map.route.waypoints`)으로 만든 미션을 지도 모드 시뮬레이터(`amode_drive.sim.run`, 신호 `sim`)로 돌렸다. 정류장 12곳 + 대기소의 모든 순서쌍 156개 × 신호 위상 2개 = 312회, 그리고 각 쌍의 최단 경로에서 차로 하나를 닫은 우회 경로 134회(우회로가 없는 22쌍 제외).

| | 운행 | 도착 | 신호 위반 | 정지선 정지 위치 | 차선 변경 | 차로 커버 |
|---|---|---|---|---|---|---|
| 최단 경로 | 312 | 312 | 0 | 332회, −1 ~ +49 mm (허용 −5 ~ +60) | 0 | 43/60 (바깥 차로는 최단 경로에 안 나옴) |
| 우회 경로 | 134 | 134 | 0 | 허용 안 | 87 | 59/60 |

발견해서 고친 것: `bottom_e`가 막히면 플래너가 **대기소 마당(`depot_in → aisle → exit → out`)을 지름길로** 잡았고, 통로 끝 제자리 회전이 없어 38회 모두 도착 못 함. `amode_map.route.plan`이 대기소 차로를 cargo 전용 차로처럼 출발지·목적지가 대기소일 때만 쓰도록 바꿨다(그 경우 우회로 없음 → 관제는 원래 경로 유지).

남은 것(주행팀): ① 대기소 출발 시 통로에서 220 mm 벗어남(KC-154, 기존). ② 정류장 S2 · S11 · S12 앞 마지막 lanelet(`left_in_d`, `top_in_c`, `right_in_d`)에서 횡오차 41 ~ 60 mm가 전체 446회 중 20회 — 허용 40 mm를 조금 넘고 차체 가장자리는 아직 차선 안. 실차 전에 원인(정차 접근 감속 중 조향?)을 봐야 한다.
스크립트: `/tmp`가 아닌 저장소에 넣지 않았다(결과만 기록). 실차 확인은 아직이다.

## 관제 4대 통합 시뮬레이션에서 고친 브레인 동작 (2026-12-15, 주행팀 검토 요청)

`tests/integration/fleet_sim.py`(저장소 루트)로 관제 + 에이전트 4개 + 브레인 4개를 `World`에서 1시간 돌리다 찾은 것이다. 단일 시나리오(F1~F5, T, V)에서는 안 나오고, 관제가 주행 중 경로를 바꾸거나 차량이 서로 기다릴 때 나온다. 모두 `amode_drive/brain.py` · `localize.py` · `ros/brain_node.py`의 작은 변경이고 기존 테스트 80개는 그대로 통과한다.

| 변경 | 왜 |
|---|---|
| `Brain.retarget(stops, odom, name)` 추가, `brain_node`는 **주행 중**(`last.v > 0.005`) 들어온 `start`를 retarget으로 처리 | `start`는 새 Brain을 만들고 첫 정류장 차로 중심에 지도를 다시 고정한다. 커브에서 하면 방향이 5° 틀어지고 횡오차가 2 m까지 커졌다. retarget은 위치 추정을 유지하고 미션만 바꾼다. 서 있을 때의 `start`는 그대로(방향 오차 리셋 효과가 필요) |
| retarget 경로는 로봇 **0.3 m 뒤**에서 시작 | 로봇에서 시작하는 경로는 뒤쪽이 없어 커브에서 `Localizer._along`이 매 프레임 추정을 뒤로 끌어 멈추게 했다 |
| `_hold_heading`(ZUPT)를 미션 종료 후에도 수행 | 호출 사이 정차 중 자이로 드리프트가 보정되지 않아 다음 출발이 10° 틀어진 채 시작했다 |
| ZUPT 정지 판정을 명령 속도가 아니라 **오도메트리 이동량**으로 | 제동 중 회전을 드리프트로 지워 정지할 때마다 방향 오차가 쌓였다 |
| `Localizer`: along 보정량 ≤ 주행 거리 × `along_share`(0.15) | 방향 오차가 있는 커브에서 along 맞춤이 주행 속도만큼 뒤로 끌었다. 오도메트리 스케일 오차(3 %)에는 충분한 한도 |
| 에이전트 `STOP`의 정지 사유를 명령의 `reason_code`로 보고 | 관제의 교차로·합류 대기(`INTERSECTION_WAIT`)를 운영자 정지와 구분 |

알려진 한계(그대로): 방향 보정은 보이는 차선 구간 전체가 직선일 때만 한다(`yaw_accept`/`straight`). 짧은 차로가 이어지는 G-3 윗변에서는 커브가 시야에 들어 방향 오차가 시뮬레이션 자이로 바이어스(0.11°/s)만큼 천천히 쌓인다. 정차할 때마다 리셋되어 운행에는 지장이 없었지만, 실차 EKF의 yaw 드리프트가 더 크면 다시 봐야 한다.

## 시뮬레이션 결과 (simulated, 2026-12-10, 지도 0.3.0)

차선 인식 잡음(점 4 mm, 프레임 6 mm, 3 % 손실, 80 ms 지연), odom 3 % 길이 오차와 0.11 °/s 자이로 드리프트, 명령 지연 60 ms, 시작 위치 오차(8 mm, 1.5°)를 넣었습니다. 시드 8개 × 시나리오 5개 = 40회 모두 통과했습니다(F6은 시드 4개).

| 시나리오 | 시간 | 비전 추종 비율 | 비전 구간 최대 횡오차 | 지도 구간 최대 | 확인한 것 |
|---|---|---|---|---|---|
| F1 | 103 s | 95 % | 12~16 mm | – | 한 바퀴, 보호구역 최고 0.060 m/s |
| F2 | 99 s | 24 % | 22~27 mm | 24~31 mm | 정지선 앞 범퍼 32~44 mm, 우회전 → 좌회전 |
| F3 | 60 s | 56 % | 11~14 mm | 9~18 mm | 적색 대기 후 출발, 신호 위반 0, 정지 30~37 mm, 보호구역 0.060 m/s |
| F4 | 42 s | 26 % | 19~35 mm | 19~39 mm | 차선 변경 2회 |
| F5 | 56 s | 53 % | 23~33 mm | 24~39 mm | 추월 1회, 다른 차량과 중심 거리 0.179 m 이상, 충돌 0 |


비전 추종 비율이 낮은 시나리오는 교차로·연결 회전·차선 변경(지도 유도 구간)이 길거나 정지선에서 오래 기다리기 때문입니다.

판정 기준: 도착, 충돌 없음, 비전 구간 횡오차 40 mm 이하(차체 가장자리가 자기 차선 선 위), 지도 구간 50 mm 이하, 적색 통과 0, 정지 위치 0~60 mm, 보호구역 0.062 m/s 이하. 더 나쁜 조건(차선 20 % 손실, 지연 150 ms)도 통과했고, odom 오차 5 % 또는 차선 잡음 2배에서는 F5의 오른쪽 변 복귀 차선 변경이 43~49 mm로 기준을 넘었습니다(시드 2).

## 실차 전에 확인할 것

| 항목 | 내용 |
|---|---|
| V6 `local_path` 좌표계 | `header.frame_id`가 odom 또는 `base_footprint`라고 가정했습니다. 다르면 `brain_node`가 받지 못하고 지도만으로 갑니다(로그 확인). |
| LiDAR 장착 방향 | 0°가 로봇 앞이 아니면 `scan_yaw:=3.1416`(노트북), 가드 `-p scan_yaw:=3.1416`(Pinky) |
| DDS 전송 | 컨테이너를 `FASTDDS_BUILTIN_TRANSPORTS=DEFAULT`로 띄웁니다. 비전 팀 기본값 `LARGE_DATA`로 Pinky와 통신이 안 될 수 있어서입니다. |
| 시작 위치 | 시작 지점에 놓은 위치가 지도 기준이 됩니다. 2 cm, 3° 안으로 놓으세요. |
| 신호 | 카메라로 신호등을 읽지는 않습니다. 신호 상태는 신호 제어기(관제)에서 받습니다. |
| 표지판 | 카메라로 표지를 읽지 않고, 지도의 속도 구역을 씁니다. |
| 차량 폭 | 결합 모듈 포함 152 mm면 좌우 여유가 21 mm라 기준(40 mm)을 넘을 수 있습니다. 시뮬레이션 차체는 120 mm입니다. |
| 하차 정지 위치 | 직선 상자 칸에서는 진행 방향 위치를 보정할 수 없어 3 cm 정도 일찍 섭니다. 상자 칸 가로선을 정지선처럼 인식하거나 구조물 스토퍼로 맞춰야 합니다. |
| 마당 곡선과 안쪽 차로 | 마당 곡선이 오른쪽·왼쪽 안쪽 차로를 가로지릅니다. 그때 안쪽 차로 차량과 만나지 않게 관제가 순서를 정해야 합니다. |

## 테스트

```sh
uv run --locked python -m unittest discover -s Equipment/AMOVehicle/AmoControlBoard/DrivingController/basic_drive/tests -t Equipment/AMOVehicle/AmoControlBoard/DrivingController/basic_drive
```

ROS 노드는 ROS가 있는 환경(비전 팀 이미지, Pinky)에서만 실행됩니다. 단위 시험은 ROS 없이 돕니다.
