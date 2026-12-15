# ROS 2 공용 인터페이스

차량, 차고, 신호 장치와 서비스가 공유할 메시지·서비스·액션 정의를 관리합니다.

## 연동 범위

발행자와 구독자, 단위와 좌표계, 시간 기준, QoS 및 호환 버전을 기록합니다.

## 통합 전 검증

Jazzy에서 생성과 빌드, 송수신 호환성, 중복·지연·재연결 처리를 검증합니다.

## 패키지 내용 (v0.1.0)

[Interface Specification v2](https://k8c1.atlassian.net/wiki/spaces/K8C1sesac/pages/22511664)의 IF-04/05 정의를 ROS 2 패키지로 옮겼다.

| 파일 | 토픽·서비스 | 방향 | QoS |
| --- | --- | --- | --- |
| `msg/VehicleCommand.msg` | `/amo/vehicle_{id}/cmd` | 관제 → 차량 | Reliable, KeepLast 10 |
| `msg/CommandResult.msg` | `/amo/vehicle_{id}/cmd_result` | 차량 → 관제 | Reliable, KeepLast 10 |
| `msg/VehicleEvent.msg` | `/amo/vehicle_{id}/event` | 차량 → 관제 | Reliable, KeepLast 50 |
| `msg/VehicleStatus.msg` | `/amo/vehicle_{id}/status` | 차량 → 관제 | Best Effort, KeepLast 1, 약 2 Hz |
| `srv/Register.srv` | `/amo/register` (도메인마다 하나) | 차량 → 관제 | 서비스 |

Pinky는 대마다 도메인이 다르다(PINKY-01~04 = 30~33). 차량은 자기 도메인의 `/amo/register`를 부르고, 받은 `vehicle_id`로 토픽 이름을 만든다.

차량 쪽이 지킬 것:

1. 시작할 때와 연결이 끊겼다 돌아올 때마다 등록하고, 자기 현재 상태(재부팅 직후면 `CHARGING`)를 함께 보낸다.
2. 등록 응답을 받으면 `cmd`를 구독하고 **곧바로 status를 한 번 보낸다.** 관제는 이 첫 보고를 받은 뒤에 대기 중인 명령을 보낸다.
3. `seq`는 `cmd_result`, `event`, `status` 토픽마다 따로 1부터 센다. 모든 보고에 받은 `epoch`를 넣는다.
4. 이전 `epoch`의 명령, 이미 처리한 `command_id`, `valid_until`이 지난 명령은 실행하지 않는다(지난 명령은 `REJECTED`, 사유 `EXPIRED`).
5. 상태가 바뀌면 `STATE_CHANGED` 사건으로 알린다. `CommandResult COMPLETED`로는 관제 상태가 바뀌지 않는다.
6. `MOVE_TO`에 `route_lanes`/`route_s`가 있으면 관제가 계획한 경로다: 그 (차로, 거리) 점들을 순서대로 지나 목적지에 간다.
   이미 지난 점은 건너뛴다. 비어 있으면 차량이 스스로 길을 정한다.
7. `APPLY_ROUTE`는 `route_revision_id`가 가리키는 `MOVE_TO`의 경로만 바꾼다(목적지는 그대로). 그 `MOVE_TO`를 수행 중이 아니면 `REJECTED`(`NO_DRIVE`),
   받았으면 `ROUTE_APPLIED` 사건과 `COMPLETED`(`applied_revision_no` = `revision_no`)로 답한다.

`VehicleCommand.msg`에 `route_lanes`, `route_s`가 추가됐다(2026-12-15). 관제·차량 양쪽에서 `colcon build`를 다시 해야 한다.

## 빌드

```bash
source /opt/ros/jazzy/setup.bash
mkdir -p ~/amo_ws/src && ln -s "$(pwd)/interfaces/amo_msgs" ~/amo_ws/src/amo_msgs
cd ~/amo_ws && colcon build --packages-select amo_msgs
source install/setup.bash
ros2 interface show amo_msgs/msg/VehicleCommand
```

관제 쪽은 `Service/AMOMainServer/AmoMainControlService/amo_main_control/adapters/ros/`, 차량 쪽은 `Equipment/AMOVehicle/AmoControlBoard/DrivingController/basic_drive/amode_drive/ros/vehicle_agent.py`(실제 Pinky, KC-152)와 관제 폴더의 `fake_pinky.py`(시험용)다.
