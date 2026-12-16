# G3 최종 주행 코드 c2.27z14 (Claude, 2026-12-16) — 현재 기준판

RViz 2D Goal Pose(map) 한 번으로 목표까지 카메라 우선 주행. 주차 칸 D1~D4 출차 포함.
`g3_final_c227z7/` 은 이전판(이력). 새로 쓰는 사람은 이 폴더를 쓰세요.

## 실행 (PC)
    bash <이 폴더>/run_localization.sh                                   # 아래 1
    bash <이 폴더>/connect_pinky.sh <로봇 IP>                            # 위 3 (PC 프롬프트에서)
    bash <이 폴더>/run_relocalize_hint.sh --yaw-hint <deg> [--xy-hint X Y]  # 아래 3, armed=false 상태에서
    bash <이 폴더>/run_monitor.sh                                        # 목표 클릭 전에 (기록: ~/amode_runs)
    AMODE_G3_SIGNAL=0 bash <이 폴더>/run_drive_udp.sh                    # 아래 2
    (로봇) timeout 6 ros2 topic pub -r 10 --times 8 /amode/arm std_msgs/msg/Bool '{data: true}'
arm 이 꺼진 채로 목표를 찍으면 경로 미리보기만 함. 주행 중 새 목표를 찍으면 먼저 정지 → 다시 찍어야 출발.
결과 이벤트: `arrived`(도착) / `abort`(중단, 이유 포함).
의존: ~/fms_repo_1/.../basic_drive, ~/amode_pc/turns_patch, ~/amode_pc/pc_env.sh,
~/calib/pinky_de7b.yaml(기본 보정), Docker 이미지 amode-lane-v4:jazzy-cpu.
다른 Pinky: NEW_ROBOT_GUIDE.md, make_robot_kit.sh (보정 yaml 은 4번째 인자, e039 보정: calib/pinky_e039.yaml).

## z7 → z14 변경
- z8: 좌하단 코너에서 차선 구분 흰 점선을 우선 추종(2차선, 9.75 cm, ≤4.5 cm/s)
- z9/z10: 진입로(turn_left_to_w, turn_top_to_n, turn_right_to_e) 우회전 — 유도 점선에 원을 맞춰
  차로 중심 곡선을 odom 에 고정하고 끝까지 추종(가까운 표시만, 15 cm 이상 퍼진 점선만)
- z11: 진입로 곡선 반경 21~28 cm 제한 / 고정한 곡선을 끝까지 돌고 69~112° 면 진입 완료 /
  이미 돈 뒤 'unexpected bend direction' 재시도 무한 반복 방지
- z13: 동쪽→오른쪽 합류(turn_e_to_right) — 카메라로 확인한 합류 정지선을 곡선 시작으로,
  정지 위치를 차로 중심으로 반경 24.75 cm 우회전 곡선을 고정(전용 곡선 인식이 잡으면 그쪽 우선) /
  합류도 재시도 무한 반복 방지
- z14: 좌하단 코너 전용 점선 규칙(z6/z7/z8)을 코너 시작 0.40 m 이내 또는 20° 이상 돈 뒤에만 사용
  (오른쪽에서 아래 도로로 올 때 1.3 m 앞에서 켜져 도로 이탈하던 문제)
- relocalize: --xy-hint 지원(u 키트 도구)
- 쓰지 않음: z12(진입로 끝 방향 보정, 실주행 실패)

## 실주행 확인 (2026-12-16, de7b)
- z14 그대로(15:56): 서쪽 도로 출발 → 서쪽 정지선 → 교차로 직진 x_w_e → 동쪽 합류 우회전 →
  오른쪽 도로 → 우하단 코너 → 아래 도로/학교 구역 → bottom_f 앞 14.7 cm (도착 판정은 실패, 아래 참고)
- 이전판으로 확인(변경 영향 거의 없음): 경로 03 (z7 14:31, z10 14:49, 4.0 cm), 경로 02 (z7 14:40, 4.3 cm),
  D2 출차 → 좌하단 2차선 → 좌상단 → 위쪽 도로 2차선 (z7 11:49, 4.2 cm), 진입로 우회전 turn_left_to_w (z11 15:12),
  교차로 직진 x_w_e 3회, 동쪽 합류 우회전 2회(z13/z14)

## 미확인 / 알려진 문제
- 도착 판정: 옆으로 9 cm 넘게 벗어나면 `passed goal without odometry confirmation`(abort). 관제 연동 전 보완 예정(z15)
- 미확인: 교차로 좌회전 x_w_n, 북쪽→위쪽 합류 turn_n_to_top, 우하단→좌하단 코너(오른쪽 진입)+유도 점선 옆 통과,
  D1/D3/D4 출차, 차고지 입차(주차 칸으로 들어가기: 미구현)
- turn_left_to_w 진입 후 서쪽 도로에서 차로 중심보다 약 8 cm 왼쪽
- LiDAR 장애물 정지 꺼짐(stop_m 0.0). 유지: arm 해제, 통신 끊김, 센서 끊김, odom 확인 정지
- 다른 로봇은 그 로봇 카메라 보정 필요(보정 없이 de7b 보정 사용 시 차선 변경 실패 사례: e039)

## relocalize 힌트 (run_relocalize_hint.sh, 맵 좌표)
| 시작 | 힌트 |
|---|---|
| 경로 01/03 시작 | --yaw-hint -110 --xy-hint 2.33 0.46 |
| 경로 02 시작 | --yaw-hint -19 --xy-hint 0.52 0.49 |
| 서쪽 도로(정지선 앞, 동쪽 방향) | --yaw-hint 163.5 --xy-hint 1.77 0.33 |
| D1 | --yaw-hint 164 --xy-hint 1.91 0.55 |
| D2 | --yaw-hint -16 --xy-hint 1.53 0.66 |
| D3 | --yaw-hint 164 --xy-hint 1.96 0.73 |
| D4 | --yaw-hint -16 --xy-hint 1.58 0.84 |
