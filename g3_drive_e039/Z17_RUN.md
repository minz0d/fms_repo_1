# G3 c2.27z17_codex 실차 확인

de7b · ROS_DOMAIN_ID 30 · 12월 15일 최종 지도. 새 폴더에서 실행하며 기존 주행기와 동시에 켜지 않는다. z17은 아직 실차에서 검증하지 않았다.

**z17의 기본 설정은 전방 장애물 자동 정지가 꺼져 있다.** 출입을 통제한 빈 모형 트랙에서만 확인한다. 사람이 들어오거나 다른 로봇이 움직이면 시작하지 않는다. 통신이 끊겨도 로봇 전원을 즉시 차단할 수 있도록 준비한다. 실제 바퀴 정지를 확인한 뒤 옮긴다.

라이다 유효점이 30개 미만이면 PC 주행기와 핑키 가드가 즉시 정지 명령을 낸다. 0.40초 안에 새 정상 스캔이 연속 두 번 들어오고 나머지 조건도 정상이면 같은 목표를 이어간다. PC에서 복구 시간이 지나면 목표를 취소한다. 핑키에서도 이상이 지속되면 가드를 해제한다. 자동으로 다시 주행을 허용하지 않는다.

## z16에서 전환하기

### 1. 위 4번 Pinky에서 해제

```bash
timeout 6 ros2 topic pub -r 10 --times 8 /amode/arm std_msgs/msg/Bool '{data: false}'
timeout 6 ros2 topic echo --once /amode/guard_status std_msgs/msg/String --field data
echo "$SSH_CONNECTION"
```

`"armed": false`와 정지를 확인한다. 아래 2번 PC에서 기존 주행기를 Ctrl+C로 종료하고 프롬프트가 돌아올 때까지 기다린다. 마지막 출력의 세 번째 값이 현재 접속한 핑키의 IP다. 브링업, AMCL, RViz, 기록 모니터는 정상이라면 그대로 둔다.

### 위 3번에서 카메라와 가드를 함께 재시작

기존 카메라·가드 SSH 창에서 Ctrl+C를 누른다. 노트북의 `sangwon` 프롬프트로 돌아온 뒤 다음을 실행한다. 입력 요청이 뜨면 위 4번에서 확인한 핑키 IP를 입력한다.

```bash
read -rp 'Pinky IP ' IP && bash ~/Documents/ChatGPT/amode/deliverables/g3_goal_20261215_c227z17_codex/connect_pinky.sh "$IP"
```

이 창을 켜 둔다. 위 4번에서 아래 명령으로 새 가드의 `"armed": false`를 다시 확인한다.

```bash
timeout 6 ros2 topic echo --once /amode/guard_status std_msgs/msg/String --field data
```

### 2. 아래 3번 PC에서 해당 출발 위치 확인

아래 화살표는 빨간 30 구역이 아래에 있는 도면을 기준으로 한다. RViz가 돌아가 있으면 도면 방향부터 맞춘다. 실제 차체를 해당 칸이나 차로 중앙에 정렬한 뒤 아래에서 해당 코스 명령 한 줄만 선택한다. 좌표는 RViz map 기준이며 힌트는 위치 후보를 좁힐 때만 쓰인다.

```bash
K=~/Documents/ChatGPT/amode/deliverables/g3_goal_20261215_c227z17_codex
```

**① D2 → 서쪽 진입 → 북쪽 출구.** 녹색 주차장 오른쪽 위 칸에서 통로 방향 ←. 목표는 중앙 횡단보도 위, 노란선 오른쪽 차로 중앙 ↑. 목표 (0.965, −0.045) m, 방향 −106.5°. 12월 17일 10시 19분 실패 구간을 다시 확인한다.

```bash
bash "$K/run_relocalize_hint.sh" --yaw-hint -16.5 --xy-hint 1.528 0.658
```

**② 좌측 바깥 차로 → 차선 변경 → 좌상단 → 북쪽 진입 → 동쪽 출구.** 주차장 위쪽 두 칸과 같은 높이에서 왼쪽 외측 차로 ↑. 목표는 교차로 오른쪽 횡단보도와 합류선 사이, 노란선 아래 차로 →. 목표 (0.839, 0.603) m, 방향 163.5°. 12월 16일 14시 31분 성공 경로다.

```bash
bash "$K/run_relocalize_hint.sh" --yaw-hint -106.5 --xy-hint 2.319 0.439
```

**③ 30 보호구역 → 주차장 앞 직진 → 좌하단 2차로 → 서쪽 진입.** 하단 30 숫자 바로 오른쪽에서 ←. 목표는 서쪽 진입 직후, 정지선 약 19 cm 전 노란선 아래 차로 →. 목표 (1.716, 0.344) m, 방향 163.5°. 12월 17일 10시 24분 성공 경로다.

```bash
bash "$K/run_relocalize_hint.sh" --yaw-hint -16.5 --xy-hint 0.861 1.308
```

`RELOCALIZED` 출력과 RViz 위치, 차로, 방향, 스캔의 벽 정렬을 확인한다. 다르면 주행을 해제한 채 위치를 바로잡는다. 힌트가 맞지 않으면 같은 창에서 `bash "$K/run_relocalize.sh"`로 자동 추정할 수 있다.

### 3. 아래 1번 PC에서 모니터가 꺼져 있을 때만 실행

```bash
bash ~/Documents/ChatGPT/amode/deliverables/g3_goal_20261215_c227z17_codex/run_monitor.sh
```

### 4. 아래 2번 PC에서 주행기 실행

```bash
AMODE_G3_Z15=1 AMODE_G3_Z16=1 AMODE_G3_SIGNAL=1 AMODE_ZEBRA_MASK=1 \
bash ~/Documents/ChatGPT/amode/deliverables/g3_goal_20261215_c227z17_codex/run_drive_udp.sh
```

`G3 READY | c2.27z17_codex | west left=True`를 확인한다. 해제 상태로 RViz에서 먼저 목표를 찍어 제시한 코스와 계획선이 맞는지 확인한다. ① 출차 궤적은 별도 제어하므로 계획선은 하단 도로에서 시작할 수 있다.

### 5. 위 4번 Pinky에서 주행 허용 후 RViz로 이동

```bash
timeout 8 ros2 topic pub --once -w 2 --keep-alive 1 /amode/arm std_msgs/msg/Bool '{data: true}'
timeout 6 ros2 topic echo --once /amode/guard_status std_msgs/msg/String --field data
```

`"armed": true`가 확인되면 RViz에서 2D Goal Pose를 새로 한 번 찍는다. 목표 위치에 화살표 꼬리를 놓고 차로 진행 방향으로 드래그한다. 주행 중 다시 찍으면 기존 목표가 취소된다.

각 주행 종료 후 위 4번에서 1단계 해제를 반복한다. 다음 출발점으로 옮기고 2단계로 위치를 확인한 뒤 5단계를 진행한다. 주행기와 모니터는 계속 켜 둔다.

## 기록과 비교

기록은 `~/amode_runs/g3_*.jsonl`과 같은 이름의 MP4에 저장된다. z17은 스캔 이상이 발생했을 때 `scan hold`와 유효점 개수를 기록한다. 복구 시 `scan recovered`, 기한 초과 시 `invalid scan: recovery timeout`이 남는다.

z16에서 이어받은 첫 코스에서 `turn_left_to_w` 다음 `V2L x_w_n`이 나와야 수정 범위에 해당한다. 점선이 유지되면 보완 동작 없이 정상 경로를 따른다. 보완 시 `west_camera_approach`가 표시되고 JSONL에 `z16_guided`, `z16_support`, `z16_stop_confirmed`, `z16_recovered`가 남는다. 대기가 발생하면 `z16_wait`를 확인한다. ②와 ③은 보완 동작이 작동하지 않아야 한다.

주행 해제 후 기존 주행기를 종료하고 4단계 명령의 `AMODE_G3_Z16=1`을 `AMODE_G3_Z16=0`으로 바꾸면 같은 패키지에서 보완만 끌 수 있다. 이 설정은 z16의 서쪽 진입 보완에만 적용된다. 기존 z16 폴더는 그대로 유지된다.
