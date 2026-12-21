# Pinky G3 c2.27z18 실차 확인 순서

12월 17일 z17의 주행 5건을 분석해 별도 폴더에 준비했다. z18은 실차에서 아직 확인하지 않았다. 경로 생성기, 차선 변경, 지도, 주차 출발, 가드, 모니터 파일은 z17과 동일하다. 아래 순서는 z17의 브링업, 가드와 카메라, 위치 추정, RViz가 실행 중인 상태를 기준으로 한다.

**기존 설정에서 전방 장애물 자동 정지가 꺼져 있다.** 사람과 다른 로봇이 들어오지 않는 빈 모형 트랙에서만 사용한다. 필요하면 바로 전원을 차단할 수 있도록 준비하고, 주행 허용을 해제한 뒤 바퀴가 멈춘 것을 확인하고 차체를 옮긴다.

### 1. 위 4번 Pinky에서 해제

```bash
timeout 6 ros2 topic pub -r 10 --times 8 /amode/arm std_msgs/msg/Bool '{data: false}'
timeout 6 ros2 topic echo --once /amode/guard_status std_msgs/msg/String --field data
```

`"armed": false`와 정지를 확인한다. 아래 2번 PC에서 기존 주행기를 Ctrl+C로 종료하고 프롬프트가 돌아올 때까지 기다린다. 브링업, AMCL, RViz, 기록 모니터는 정상이라면 그대로 둔다.

### 2. 아래 3번 PC에서 출발 자세 확인

빨간 30 구역이 아래에 있는 도면 기준이다. 좌표와 각도는 RViz의 map 좌표계다. 매번 실제 위치와 방향을 먼저 맞춘다. 터미널에 경로를 한 번 지정하고 해당 코스의 명령 하나만 실행한다.

```bash
K=~/Documents/ChatGPT/amode/deliverables/g3_goal_20261215_c227z18_codex
```

**① D2에서 출발해 서쪽으로 진입한 뒤 북쪽으로 좌회전**

녹색 주차장 오른쪽 위 칸에서 통로 쪽으로 ←. 도착점은 중앙 횡단보도를 지난 뒤 노란선 오른쪽의 북행 차로 ↑. 10시 57분에 찍었던 목표와 같은 지점으로 (0.940, −0.132) m, −106.5°를 사용한다.

```bash
bash "$K/run_relocalize_hint.sh" --yaw-hint -16.5 --xy-hint 1.528 0.658
```

**② 왼쪽 외측 차로에서 북쪽 진입 후 동쪽 S4 앞으로 좌회전**

주차장 위쪽 칸 높이에서 가장 왼쪽 외측 차로 중앙 ↑. 왼쪽 상단 커브를 돌아 위쪽 도로에서 교차로로 들어간다. 목표는 오른쪽 횡단보도를 지나 노란선 아래 동행 차로 →. 10시 59분 목표를 차로 중심에 맞춘 (0.795, 0.617) m, 163.5°다.

```bash
bash "$K/run_relocalize_hint.sh" --yaw-hint -106.5 --xy-hint 2.334 0.419
```

**③ S4 중심에서 동쪽 외곽에 합류해 우하단 커브와 30 구역 통과**

동쪽 횡단보도와 외곽 합류선 사이, 노란선 아래 차로 →. 양보선 가까이까지 밀어 놓지 말고 S4 중심에서 출발한다. 11시 14분에 찍었던 하단 좌행 차로의 목표를 중앙에 맞춘 (1.714, 1.056) m, −16.5°로 ←.

```bash
bash "$K/run_relocalize_hint.sh" --yaw-hint 163.5 --xy-hint 0.842 0.603
```

**④ 성공 경로 재확인용 D4에서 서쪽 직진 후 S4 앞까지**

녹색 주차장 오른쪽 아래 칸에서 통로 방향 ←. ②와 같은 목표로 (0.795, 0.617) m, 163.5° →. 계획선이 서쪽에서 동쪽으로 직진하는지 확인한다.

```bash
bash "$K/run_relocalize_hint.sh" --yaw-hint -16.5 --xy-hint 1.582 0.840
```

`RELOCALIZED`와 RViz의 차체 위치, 진행 방향, 벽과 스캔 정렬을 확인한다. 실제 위치와 다르면 주행 허용을 해제한 상태로 다시 맞춘다. 위 4번에서 가드 상태가 나오지 않으면 먼저 가드와 네트워크를 확인한다.

### 3. 아래 1번 PC에서 모니터가 꺼져 있을 때만 실행

```bash
bash ~/Documents/ChatGPT/amode/deliverables/g3_goal_20261215_c227z18_codex/run_monitor.sh
```

### 4. 아래 2번 PC에서 주행기 실행

```bash
AMODE_G3_Z18=1 AMODE_G3_SIGNAL=1 AMODE_ZEBRA_MASK=1 \
bash ~/Documents/ChatGPT/amode/deliverables/g3_goal_20261215_c227z18_codex/run_drive_udp.sh
```

`G3 READY | c2.27z18_codex | z18=True`를 확인한다. 해제 상태로 RViz에서 먼저 목표를 찍어 제시한 코스와 계획선이 맞는지 확인한다. ① 출차 궤적은 별도 제어하므로 계획선은 하단 도로에서 시작할 수 있다.

### 5. 위 4번 Pinky에서 주행 허용 후 RViz로 이동

```bash
timeout 8 ros2 topic pub --once -w 2 --keep-alive 1 /amode/arm std_msgs/msg/Bool '{data: true}'
timeout 6 ros2 topic echo --once /amode/guard_status std_msgs/msg/String --field data
```

`"armed": true`가 확인되면 RViz에서 2D Goal Pose를 새로 한 번 찍는다. 목표 위치에 화살표 꼬리를 놓고 차로 진행 방향으로 드래그한다. 주행 중 다시 찍으면 기존 목표가 취소된다.

각 주행 종료 후 위 4번에서 1단계 해제를 반복한다. 다음 출발점으로 옮기고 2단계로 위치를 확인한 뒤 5단계를 진행한다. 주행기와 모니터는 계속 켜 둔다.

## 기록을 확인하는 방법

아래 1번의 도착 표시와 실제 차로를 모두 확인한다. 다음 주행을 시작하기 전에 정지 위치도 살펴본다. 파일은 `~/amode_runs/g3_*.jsonl`과 같은 이름의 MP4다. 영상의 재생 시각과 주행 경과 시각은 다를 수 있다.

| z17 기록 시각 | 구간 | 확인한 현상 | z18에서 확인할 기록 |
| --- | --- | --- | --- |
| 10시 57분 30초 | D2 → 서쪽 진입 → 북쪽 출구 | 정지선에서 점선 3개를 보고도 6초 동안 좌회전 곡선을 확정하지 못함. 스캔 이상은 0.2초 후 복구 | `V2L x_w_n`, 기존 계산이 실패하면 `guide_reason`의 `z18 west3`, 이후 회전 진행 여부 |
| 10시 59분 36초 | 북쪽 진입 → 동쪽 출구 | 직전 우회전 후 57.88초에 좌회전 제어로 전환. 58.53초부터 `no_lane`. 7회 재시도 후 300초 녹화 한도에 도달 | 저장 곡선으로 진입하면 `z18 north handoff`, 필요할 때 `fresh yellow divider to LK5`, 이후 `V2L x_n_e` 좌회전과 출구 인식 |
| 11시 14분 53초 | S4를 지나 출발 → 동쪽 합류 | 양보선을 확정하지 못한 상태에서 회전 근거가 사라져 12.18초에 종료 | 정상 양보선이 잡히면 기존 `stopline_arc`, 보완이 필요하면 `z18 east: yield sighting confirmed by near row` |
| 10시 54분 57초와 11시 13분 32초 | D4 → 교차로 직진 → S4 앞 | 두 번 모두 도착. 클릭 대비 오도메트리 오차 6.2cm와 5.8cm | `straight x_w_e` 다음 `finish`, 이어서 `arrived` |

보완 동작은 해당 조건에서만 실행되므로 정상 주행 중에는 위 문구가 생략될 수 있다. D2의 이전 로그에는 탈락한 점선 좌표가 없어 정확히 어느 기하 조건이 어긋났는지 단정할 수 없다. 북쪽의 전환 위치 비교는 출발 위치와 바퀴 이동량으로 추정했다. 동쪽 합류는 기존 정지와 해제 절차가 끝난 뒤에만 새 보완 경로를 사용할 수 있다.

## z17로 복귀

1단계로 주행 허용을 해제하고 아래 2번 주행기를 종료한 뒤 다음 명령을 실행한다. 모니터와 z17 가드는 그대로 둔다.

```bash
AMODE_G3_SIGNAL=1 AMODE_ZEBRA_MASK=1 bash ~/Documents/ChatGPT/amode/deliverables/g3_goal_20261215_c227z17_codex/run_drive_udp.sh
```

같은 z18 폴더에서 보완 기능만 끄려면 4단계의 `AMODE_G3_Z18=1`을 `AMODE_G3_Z18=0`으로 바꾸고 주행기를 다시 실행한다.
