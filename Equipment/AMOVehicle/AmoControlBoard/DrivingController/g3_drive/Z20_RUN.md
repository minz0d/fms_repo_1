# Pinky G3 z20 실행 안내

2026년 12월 17일 · c2.27z20_codex · ROS 2 Jazzy · 도메인 30 · 한 번에 목적지 하나

**기존 z19에서 상시 전방 장애물 자동 정지가 꺼져 있다.** z20은 가드 파일을 변경하지 않는다. 사람과 다른 로봇이 들어오지 않는 빈 모형 트랙에서만 사용한다. 주행을 감독하고 비상시 바로 전원을 차단할 준비를 한다. 통신이 끊기면 원격 명령으로 정지할 수 있다고 가정하지 않는다.

## 지금 z19가 실행 중이면

### 1. 위 4번 Pinky에서 주행 허용 해제

```bash
timeout 6 ros2 topic pub -r 10 --times 8 /amode/arm std_msgs/msg/Bool '{data: false}'
timeout 6 ros2 topic echo --once /amode/guard_status std_msgs/msg/String --field data
```

`"armed": false`가 보이고 바퀴가 멈춘 것을 확인한다. 출력이 없으면 가드와 연결부터 확인한다. 아래 2번 PC에서 이전 주행기만 Ctrl+C로 종료한다. 정상 실행 중인 브링업, 카메라, 가드, 지도, RViz와 모니터는 유지한다.

### 2. 아래 2번 PC에서 설치 후 주행기 시작

```bash
B=~/Documents/ChatGPT/amode/deliverables
K="$B/g3_goal_20261215_c227z20_codex"
bash "$B/make_c227z20_codex.sh" &&
AMODE_G3_SIGNAL=1 AMODE_ZEBRA_MASK=1 bash "$K/run_drive_udp.sh"
```

`INSTALLED`는 설치 결과다. **`G3 READY | c2.27z20_codex | stations=True`** 가 나와야 주행기가 준비된 상태다. 기존 키트에서 바뀐 파일이 있으면 설치가 중단된다. 같은 z20이 이미 설치되어 있으면 파일 일치 여부만 확인한다. 다른 폴더를 삭제하거나 강제로 덮어쓸 필요가 없다.

### 3. 아래 1번 PC에서 기록 모니터가 꺼져 있을 때만 실행

```bash
bash ~/Documents/ChatGPT/amode/deliverables/g3_goal_20261215_c227z20_codex/run_monitor.sh
```

`G3 모니터 대기 중`에서 기다리는 것이 정상이다. 폴더는 `~/amode_runs`다. 모니터는 한 개만 실행한다.

### 4. 아래 3번 PC에서 위치 추정과 미리보기

첫 추천은 **S4 마트 → S12 소방서**다. 도면의 빨간 30 구역이 아래에 있을 때 동쪽 횡단보도를 막 지난 노란선 아래 차로 중앙에 로봇을 놓고 오른쪽을 향하게 한다. 차축 중심을 S4에 맞춘다. 도면과 RViz는 회전 상태가 다를 수 있으므로 지점을 번호로 확인한다.

```bash
K=~/Documents/ChatGPT/amode/deliverables/g3_goal_20261215_c227z20_codex
FROM=S4
TO=S12
bash "$K/station.sh" prepare "$FROM" "$TO"
```

주차장에서 시작할 때는 예를 들어 `FROM=D4`, `TO=S3`을 지정한다. D4는 주차장 오른쪽 아래 칸에서 중앙 통로를 향해 왼쪽이다. 출발지에 로봇을 놓고 명령을 실행한다. S1~S12와 D1~D4가 출발지이고 S1~S12만 도착지다.

- `prepare`는 도면 경로를 먼저 보여주고 실제 정지 스캔으로 위치를 측정한다. 측정한 자세를 AMCL이 확인하면 전용 미리보기 토픽으로 한 번 요청한다. 출발 위치를 강제로 고정하지 않는다.
- `RELOCALIZED`와 `[preview]`, 두 번호, RViz의 실제 위치와 경로를 모두 확인한다. 주차장 출발의 도면 거리에는 출차가 포함된다. RViz 계획선과 주행기의 `road only` 거리는 출차 뒤 도로 구간부터다.
- 거절, 위치 불일치, 주행기 무응답, 자세 불확실, 같은 지점이라는 응답이면 다음 단계로 진행하지 않는다. 현재 자리에 이미 도착했다면 주행할 필요가 없다.
- S3와 S10은 선에 가까우므로 차체가 정류장 중심을 앞서면 정지 상태에서 중심보다 진행 반대 방향으로 2~3cm 옮기고 다시 측정한다. S9는 우하단 커브가 끝난 직선에서 출발한다.
- 한 터미널에서 다른 터미널로 셸 변수가 전달되지 않는다. 아래 3번 창에서만 `FROM`과 `TO`를 사용한다.

### 5. 위 4번 Pinky에서 주행 허용

주행기와 가드가 하나씩 실행 중이고 공간이 비었으며 조작자가 지켜볼 때만 실행한다. 정지용 1번 명령을 바로 사용할 수 있게 둔다.

```bash
timeout 8 ros2 topic pub --once -w 2 --keep-alive 1 /amode/arm std_msgs/msg/Bool '{data: true}'
timeout 6 ros2 topic echo --once /amode/guard_status std_msgs/msg/String --field data
```

`"armed": true`와 정상 통신을 확인한다. 구독 대기만 나오거나 상태가 불명확하면 1번으로 돌아간다. 미리보기로 준 목표는 이때 자동 실행되지 않는다.

### 6. 아래 3번 PC에서 목표를 한 번만 전송

```bash
bash "$K/station.sh" goal "$TO"
```

또는 RViz의 2D Goal Pose로 원하는 정류장 중심을 한 번 찍는다. **둘 중 하나만** 사용한다. 6cm 이내의 단일 정류장에 맞춰 목표와 차로 방향이 보정된다. 정확한 번호가 중요하면 터미널을 사용한다. 활성 주행 중의 두 번째 클릭은 기존 주행을 취소할 수 있다. `[start]`는 목표 수신, `[arrived]`는 주행기 도착 판정, `[abort]`는 중단이다. 응답이 안 오면 다시 누르기 전에 주행 허용을 해제하고 모니터를 확인한다.

### 7. 종료 후 다시 위 4번에서 1번 명령 실행

실제 정지와 `armed=false`를 확인한다. 차체를 옮기기 전에 아래 3번에서 완료 지점의 오차와 기록을 볼 수 있다.

```bash
bash "$K/station.sh" verify "$TO"
bash "$K/station.sh" report
```

`verify`는 정지 스캔으로 목표와의 차이를 출력한다. 초기 자세를 발행하지 않는다. 로봇이 목표에서 너무 멀거나 스캔이 불확실하면 검증을 거절한다. `report`는 z20 완료 로그에서 주행기 도착 판정과 중단 사유를 읽는다. 실측 검증값은 따로 기록한다. 다음 주행은 4번부터 새로 준비한다. 연속 목표를 미리 예약하지 않는다.

## 필요한 명령만 따로 사용하기

```bash
K=~/Documents/ChatGPT/amode/deliverables/g3_goal_20261215_c227z20_codex
bash "$K/station.sh" list
bash "$K/station.sh" show D4
bash "$K/station.sh" route D4 S3
```

이 세 조회는 ROS 없이 가능하다. `locate D4`는 위치만 추정하고 `preview S3`는 가드 해제 상태에서 경로만 표시한다. `prepare D4 S3`는 두 작업을 순서대로 한다.

## 창을 모두 다시 켜는 경우

먼저 PC에서 설치 명령만 실행한다. 이미 실행 중인 항목을 두 번 실행하지 않는다.

```bash
bash ~/Documents/ChatGPT/amode/deliverables/make_c227z20_codex.sh
```

위 1번 Pinky에서 모터와 라이다를 시작한다.

```bash
export ROS_DOMAIN_ID=30
ros2 launch pinky_bringup bringup_robot.launch.xml
```

위 2번 Pinky에서 현재 IP와 배터리를 확인한다.

```bash
hostname -I
battery
```

위 3번은 **PC 프롬프트**에서 연결한다. 같은 Wi-Fi의 현재 Pinky 주소를 입력한다. 위 4번은 Pinky 셸로 둔다.

```bash
read -rp 'Pinky IP ' IP && bash ~/Documents/ChatGPT/amode/deliverables/g3_goal_20261215_c227z20_codex/connect_pinky.sh "$IP"
```

위 4번에서 1번의 해제 절차를 확인한다. 아래 3번 PC에서 지도와 AMCL을 시작한다.

```bash
K=~/Documents/ChatGPT/amode/deliverables/g3_goal_20261215_c227z20_codex
bash "$K/run_localization.sh"
```

아래 4번 PC에서 RViz를 연 뒤 2~7번을 진행한다.

```bash
bash ~/Documents/ChatGPT/amode/deliverables/g3_goal_20261215_c227z20_codex/overlay/show_lanes.sh
```

## z19로 복귀

위 4번에서 주행 허용 해제 및 실제 정지를 확인하고 아래 2번 PC의 z20을 Ctrl+C로 종료한 뒤 실행한다. z19에는 정류장 전용 명령이 없으므로 기존 RViz 절차를 사용한다.

```bash
AMODE_G3_SIGNAL=1 AMODE_ZEBRA_MASK=1 bash ~/Documents/ChatGPT/amode/deliverables/g3_goal_20261215_c227z19_codex/run_drive_udp.sh
```
