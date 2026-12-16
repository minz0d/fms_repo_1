# 새 로봇에서 G3 최종 주행 코드 시험하기

이 문서는 de7b(ROS_DOMAIN_ID 30)에 맞춰진 이 폴더의 코드를 **다른 Pinky Pro**에서 시험하는 방법이다.
2026-12-16 e039(팀원 로봇, 도메인 31)로 시험하며 겪은 문제를 바탕으로 정리했다.

## 원칙
- **다른 사람 로봇의 파일을 바꾸지 않는다.** 로봇의 `~/amode_basic_drive` 등에 복사·덮어쓰기 금지.
  가드 코드는 로봇의 새 폴더 `/tmp/amode_g3_sangwon` 에만 올린다(재부팅하면 지워짐).
- 원본 키트 폴더를 고치지 않는다. `make_robot_kit.sh` 가 사본 폴더(`<키트>_<로봇이름>`)를 만든다.
- 192.168.15.51(다른 팀 로봇)에는 접속하지 않는다.
- 비밀번호(SSH/sudo)는 각자 터미널에서 직접 입력한다.

## 1. 로봇 정보 확인
| 항목 | 확인 방법 | e039 예 |
|---|---|---|
| 이름 | 로봇 라벨/핫스팟 이름. 보통 MAC 끝 4자리 | e039 |
| IP | 로봇 LCD, 또는 PC 에서 아래 명령 | 192.168.14.195 |
| ROS_DOMAIN_ID | 로봇 로그인 시 `[AMoDE] ROS_DOMAIN_ID=..` 표시 | 31 |

IP 찾기(PC): `for i in $(seq 1 254); do (ping -c1 -W1 192.168.14.$i >/dev/null && echo 192.168.14.$i) & done; wait`
핫스팟이 켜진 로봇은 그 와이파이에 붙으면 로봇 IP 가 보통 `192.168.4.1`.

## 2. 실행 폴더 만들기 (PC)
```bash
bash <이 폴더>/make_robot_kit.sh <도메인> <이름> [원본 키트 폴더] [카메라 보정 yaml]
# 예: bash make_robot_kit.sh 31 e039
```
- `~/amode_pc/pc_env_d<도메인>.sh` 와 `<키트>_<이름>/` 이 생긴다.
- 사본은 주행기·가드·localization·RViz·relocalize·모니터 모두 해당 도메인을 쓴다.
  localization tmux 세션은 `amode_pc<도메인>` (기존 `amode_pc` 와 겹치지 않음).
- `== 남은 기본값` 아래 `없음` 이 나와야 정상.

**카메라 보정:** 보정 yaml 을 안 주면 de7b 보정(`~/calib/pinky_de7b.yaml`)을 그대로 쓴다.
카메라 높이·각도가 로봇마다 달라서, 남의 보정으로는 직진·코너는 대체로 되지만
**차선 변경(VLC)처럼 cm 단위로 확인하는 단계가 실패하기 쉽다**(e039 에서 실제로 차선 변경 중 정지).
제대로 시험하려면 그 로봇 보정을 먼저 만든다(`~/amode_pc/make_v4_calibration.py`).

## 3. 터미널 배치
- 위 1~4: 로봇(`pinky@raspi`), 아래 1~4: PC(`sangwon@`). 명령 넣기 전에 프롬프트 확인.
- 아래 1~4 PC 창: `export ROS_DOMAIN_ID=<도메인>` (스크립트는 각자 다시 설정하지만, 직접 실행하는 ros2 명령용).

## 4. 실행 순서
`K=<키트>_<이름>`, `IP=<로봇 IP>` 로 읽는다.

| 순서 | 창 | 명령 |
|---|---|---|
| 1 | 위 2 | 카메라 확인 `timeout 15 rpicam-still -n -t 1000 -o /tmp/amode_cam_test.jpg 2>&1 \| tail -3; ls -l /tmp/amode_cam_test.jpg; rm -f /tmp/amode_cam_test.jpg` |
| 2 | 위 1 | `ros2 launch pinky_bringup bringup_robot.launch.xml` (15 초 정지) |
| 3 | 아래 2 | `bash $K/send_guard.sh $IP` → `복사 완료` |
| 4 | 위 3 | `exit` 로 PC 로 나온 뒤 `bash $K/connect_pinky.sh $IP` → `armed=false`, `frames sent` 증가 |
| 5 | 위 4 | `timeout 6 ros2 topic echo --once /amode/guard_status std_msgs/msg/String --field data` |
| 6 | 아래 1 | `bash $K/run_localization.sh` → `OK: map_server + AMCL active` |
| 7 | 아래 4 | `bash $K/overlay/show_lanes.sh` (RViz) |
| 8 | — | 로봇을 출발 위치에 놓는다 |
| 9 | 아래 3 | `bash $K/run_relocalize_hint.sh --yaw-hint <yaw> [--xy-hint X Y]` → `RELOCALIZED` |
| 10 | 아래 3 | `bash $K/run_monitor.sh` (**목표 클릭 전에** 켜기. 이게 있어야 `~/amode_runs` 에 기록이 남음) |
| 11 | 아래 2 | `AMODE_G3_SIGNAL=0 bash $K/run_drive_udp.sh` → 배너 `DOMAIN <도메인> (<이름>)` |
| 12 | 위 4 | arm: `timeout 6 ros2 topic pub -r 10 --times 8 /amode/arm std_msgs/msg/Bool '{data: true}'` |
| 13 | RViz | 2D Goal Pose 한 번 |

멈춤(위 4): 같은 명령에 `'{data: false}'`.
**arm 이 꺼진 채로 목표를 찍으면 경로 미리보기만 하고 출발하지 않는다.**

relocalize 힌트(맵 좌표):

| 출발 | 힌트 |
|---|---|
| 경로 01·03 출발 | `--yaw-hint -110 --xy-hint 2.33 0.46` |
| 경로 02 출발 | `--yaw-hint -19` |
| D1 | `--yaw-hint 164 --xy-hint 1.91 0.55` |
| D2 | `--yaw-hint -16 --xy-hint 1.53 0.66` |
| D3 | `--yaw-hint 164 --xy-hint 1.96 0.73` |
| D4 | `--yaw-hint -16 --xy-hint 1.58 0.84` |

## 5. 정리 (시험 후)
- 아래 2 주행기, 아래 3 모니터, 위 3 가드, 위 1 bringup: Ctrl+C
- 위 2: `rm -rf /tmp/amode_g3_sangwon` (우리가 올린 사본만)
- 아래 1: `tmux kill-session -t amode_pc<도메인>`
- 아래 창 도메인 되돌리기: `export ROS_DOMAIN_ID=30`

## 6. 겪은 문제와 해결
| 증상 | 원인 | 해결 |
|---|---|---|
| `map → base_footprint TF 없음` 으로 주행기 시작 안 함 | 처음 쓰는 로봇이라 위치가 아직 없음 | relocalize(9) 먼저, 그다음 주행기(11) |
| `가드 설정 조회 실패` | 가드(위 3)가 안 떴거나 응답 지연 | 위 3 가드 확인 후 주행기 다시 실행 |
| `0 frames sent … no JPEG from rpicam-vid yet` | 카메라 드라이버 오류. `sudo dmesg` 에 `Modules linked in` / `Call trace` | 로봇 재부팅(파일 변경 없음). 반복되면 전원 끄고 카메라 케이블 점검(로봇 주인과 상의) |
| `rpicam-still` 이 아무 출력 없이 멈춤 | 위와 같음, 또는 남은 `rpicam-vid` 가 카메라 점유 | `pgrep -af rpicam-vid` 로 우리 가드가 남긴 것만 종료 |
| 주행했는데 `~/amode_runs` 에 기록 없음 | 모니터(10)를 안 켬 | 목표 클릭 전에 `run_monitor.sh` |
| 차선 변경 중 정지 | 그 로봇 카메라 보정이 아님(de7b 보정 사용) / 출발 위치 | 로봇 전용 보정, 출발 10–15 cm 뒤로 |
| 핫스팟 이름이 안 보임 | 로봇이 실습실 공유기에 붙어 있음 | IP 스캔 또는 LCD 확인 |
| SSH 가 끊긴 뒤 명령이 PC 에서 실행됨 | 재부팅 등으로 접속 종료 | 프롬프트가 `pinky@raspi` 인지 확인 후 실행 |
