# G3 c2.27z26_signal 실행 안내

**[처음 설치하거나 z20에서 업데이트할 때](TEAM_SETUP.md)** 먼저 V2 모델을 준비하고 동일한 폴더의 가드, 주행기, 모니터를 사용하세요. 전방 장애물 자동 정지가 꺼져 있어 비어 있는 모형 트랙 전용입니다.

기준은 12월 17일 18시 35분에 사용한 z25_signal이다. 북쪽에서 동쪽으로 도는 좌회전과 별도 통신 진단을 추가했다. 실행 중인 주행기에는 자동 적용되지 않는다. 같은 PC의 기존 ROS 2 환경, 주행 이미지, 공용 주행 코드, 보정 파일, ~/Documents/yolo11 환경을 사용한다. 색상 설정은 이 폴더에 있고 V2 가중치는 팀 릴리스에서 받는다.

관제 연동은 [차량별 설정과 관제 실행](TEAM_SETUP.md#12월-18일-관제-연동-설정)을 따르세요. 아래 단독 주행 예시는 de7b 기준입니다. e039는 각 창에서 `K`를 전용 사본 `g3_drive_e039`로 지정하세요.

## 수정 범위와 확인 결과

- 북쪽에서 동쪽으로 도는 x_n_e 구간에서 정지선 접근 중 확인한 곡선을 최대 9.5초간 참고한다. 적색 대기 중에도 짧은 유도선을 앞서 확인한 곡선과 대조한다. 녹색에서 최신 유도선과 차량 위치를 다시 확인하고 기존 경로가 유효하면 우선 사용한다.
- 같은 구간에서 정지 중 검출 박스 오른쪽만 늘어나는 경우 최근 신뢰도 높은 박스의 경계로 현재 영상을 재판정한다. 기존 녹색 표결을 재사용하지 않는다. 원본과 적용 박스는 lamp.raw_box 및 lamp.box에 기록한다. 곡선 관측 결과는 north_left에 기록한다.
- 18시 35분 영상의 425~462번 38개 프레임을 정지 상태로 재분석했다. 녹색 6→17개, 황색 22→11개, 미확인 10개였다. 디버그 표시가 있는 압축 영상이고 원본 유도점이 기록되지 않아 곡선 검증은 추정 좌표와 모의 접선을 사용했다. 이 값은 영상 재분석 결과다.
- 차선 변경, 외곽 커브, 직진, 우회전과 오도메트리 중단 기준을 유지했다.

## 신호 판정

| 진입 방향 | 대상 | 경로 예시 |
| --- | --- | --- |
| 북쪽에서 좌회전 | TL-N · x_n_e | S6 → S4 |
| 북쪽에서 우회전 | TL-N · x_n_w | S6 → S1 |
| 서쪽에서 동쪽 직진 | TL-W · x_w_e | D2 → S8 |
| 동쪽에서 서쪽 직진 | TL-E · x_e_w | S10 → S1 |

- 적색, 황색, 소등, 미검출, 여러 후보가 겹칠 때, 판정 만료 시에는 정지선 앞에서 기다린다. 시간만 지나서 출발하는 조건은 위 네 경로에서 제외했다.
- 해당 신호등의 녹색을 최근 0.4초 안에 서로 다른 영상 3프레임에서 연속으로 확인해야 진입할 수 있다. 모델과 색상 검사가 모두 일치해야 한다. 주행기에서 첫 전진 명령 직전에도 다시 확인한다. 녹색이 미리 확인되면 신호 대기 시간은 없지만 정지선, 차로, 회전 유도선 확인은 유지한다.
- 교차로 진입이 확정된 뒤 신호가 시야에서 사라져도 해당 신호를 다시 기다리지 않는다. 별도 양보선과 다른 회전은 원본 규칙을 유지한다. 신호등 미검출과 카메라 전체 끊김은 다르다. 통신·카메라·오도메트리 이상 등 원본의 중단 조건은 유지한다.
- 북쪽 신호등의 적색 정지와 대기 중 곡선 검증을 실차에서 관찰했다. 오도메트리 지연으로 녹색 출발과 좌회전 완주까지 확인하지 못했다. 동쪽 신호등은 현장에서 먼저 정지 상태로 확인한다.

## 실행 중인 환경에서 전환

위 1번 브링업, 위 3번 카메라와 가드, 아래 4번 RViz, 기존 위치추정 세션이 실행 중인 상태를 기준으로 한다. 앞서 사용한 NOLIDAR=1은 주행 중 라이다 장애물 정지를 사용하지 않는다. 장치와 스캔 수신은 유지해야 한다. 사람, 다른 차량, 장애물이 없는 빈 모형 트랙에서 즉시 전원을 차단할 수 있을 때만 사용한다.

### 1. 위 4번 핑키에서 정지와 가드 해제 확인

```bash
timeout 6 ros2 topic pub -r 10 --times 8 /amode/arm std_msgs/msg/Bool '{data: false}'
timeout 6 ros2 topic echo --once /amode/guard_status std_msgs/msg/String --field data
```

실제 정지한 상태이고 최신 응답에 `"armed": false`가 표시된 경우에만 아래 2번 기존 주행기를 Ctrl+C로 종료하고 아래 1번 모니터와 기존 rosbag 녹화도 각각 Ctrl+C로 종료한다. 응답이 없거나 true라면 진행하지 않는다.

### 2. 아래 1번 PC에서 새 녹화 모니터 실행

```bash
K=~/fms_repo_1/Equipment/AMOVehicle/AmoControlBoard/DrivingController/g3_drive
bash "$K/run_monitor.sh"
```

`V2 BOX REC`가 보이면 주행 시작을 기다리는 상태다. 녹화는 주행 목표가 수락될 때 시작한다.

### 3. 아래 3번 PC에서 현재 위치 자동 추정

```bash
K=~/fms_repo_1/Equipment/AMOVehicle/AmoControlBoard/DrivingController/g3_drive
bash "$K/run_relocalize.sh"
```

출발지 번호를 고정하지 않는다. `RELOCALIZED`와 RViz 위치·방향이 맞는지 확인한다. 후보가 모호하면 가드를 해제한 채 RViz의 2D Pose Estimate에서 로봇 중심과 방향을 지정해 다시 확인한다.

### 4. 아래 2번 PC에서 신호등 연동본 실행

```bash
K=~/fms_repo_1/Equipment/AMOVehicle/AmoControlBoard/DrivingController/g3_drive
AMODE_G3_Z25=1 AMODE_G3_NOLIDAR=1 AMODE_G3_SIGNAL=1 AMODE_ZEBRA_MASK=1 bash "$K/run_drive_udp.sh"
```

`[V2] READY`와 `G3 READY | c2.27z26_signal`을 확인한다. 정지 상태에서 신호등만 미리 보려면 위 명령 맨 앞에 `G3_LIGHT_PREVIEW=N`을 붙인다. 서쪽은 W, 동쪽은 E를 사용한다. 이 옵션은 가드가 해제된 상태의 미리보기에만 작동한다. 실제 목표를 보내면 주행 경로에 맞는 신호등을 다시 선택한다. 이전 미리보기 결과는 출발에 사용하지 않는다.

### 4-1. 노트북 별도 창에서 진단과 rosbag 동시 실행

기존 녹화를 종료하고 핑키의 현재 공용 Wi-Fi 주소를 사용한다. SSH 인증이 필요하면 노트북 터미널에 입력한다. 이 명령은 핑키의 ~/amode_diag/z26/link_probe.py 파일을 전송하고 SHA-256을 대조한 다음 실행한다. 가드와 모터에는 명령을 발행하지 않는다.

```bash
K=~/fms_repo_1/Equipment/AMOVehicle/AmoControlBoard/DrivingController/g3_drive
read -rp "Pinky IPv4 " IP && bash "$K/run_diag.sh" "$IP"
```

DIAG READY가 표시되면 양쪽 /odom 수신, UDP 응답, rosbag 파일이 확인된 상태다. 동시 녹화가 필요하므로 이 창을 유지한다. 종료 시 먼저 가드 해제를 확인한 뒤 이 창에서 Ctrl+C를 한 번 누르고 report.txt 생성까지 기다린다. 핑키 쪽은 접속 종료 또는 최대 1시간 뒤 정리된다.

- 노트북 로그는 ~/amode_runs/diag_날짜_시간_식별자/ 아래 pc.jsonl, pinky.jsonl, bag/, report.txt에 저장한다. 원본 유도선 /amode/turn_guides를 함께 기록한다. 핑키 원본은 ~/amode_diag/z26/log/에 저장한다.
- 오도메트리 누락 전후의 양쪽 수신 간격, CPU 사용량과 작업 대기 비율, 독립 UDP 응답 시간과 누락, 지원하는 경우 무선 재시도 횟수를 비교한다. 네트워크 경로, 핑키 처리 부하, PC ROS/DDS 경로 중 어떤 원인이 의심되는지 구분한다. 표본이 적으면 판단을 보류한다. 공용망 혼잡이나 DDS 내부 문제를 단독으로 확정할 수는 없다.
- 첫 재시험은 S6에서 S4로 진행한다. 시작점 번호를 고정하지 않고 위치를 추정한 뒤 북쪽 진입 및 동쪽 출구가 맞는지 미리보기에서 확인한다.

### 5. 아래 3번 PC에서 경로 확인

```bash
bash "$K/station.sh" preview S4
```

목적지에 맞게 S4를 바꾼다. RViz의 2D Goal Pose로도 가드 해제 상태에서 경로 확인이 가능하다.

### 6. 위 4번 핑키에서 주행 허용

```bash
timeout 8 ros2 topic pub --once -w 2 --keep-alive 1 /amode/arm std_msgs/msg/Bool '{data: true}'
timeout 6 ros2 topic echo --once /amode/guard_status std_msgs/msg/String --field data
```

최신 응답에 `"armed": true`가 표시된 경우에만 아래 단계로 진행한다.

### 7. 아래 3번 PC에서 목표 1회 전송

```bash
bash "$K/station.sh" goal S4
```

RViz로 목표를 보냈으면 이 명령은 생략한다. 신호 대기 중 목표를 다시 찍으면 기존 주행이 취소된다. 주행 종료 후 또는 중단 시 위 4번에서 1단계 명령으로 가드를 해제한다.

## 확인할 기록

- 주행 로그와 영상은 `~/amode_runs`에 JSONL과 MP4로 저장한다. run_diag.sh로 rosbag을 함께 기록한다.
- `signal_wait`는 신호 대기, `signal_need_line`은 정지선 미확인, `signal_need_path`는 진입 경로 등 추가 조건 확인 중이다. 로그 `data.lamp`에 방향, 판정, 녹색 연속 횟수, 대기 시간, 판정 근거와 진입 여부를 기록한다.
- 오른쪽 영상 패널은 신호등을 인식한 카메라 프레임과 일치할 때만 검출 박스를 그린다. 왼쪽 초록색 곡선은 주행 경로다.
