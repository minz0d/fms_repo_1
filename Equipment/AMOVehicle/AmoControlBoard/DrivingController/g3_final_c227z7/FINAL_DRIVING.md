# G3 최종 주행 코드 c2.27z7 (Claude, 2026-12-16)

RViz 2D Goal Pose 한 번으로 목표까지 카메라 기반 주행. 주차 칸 D1~D4 출차 포함.

## 확인된 실주행 (2026-12-16, 로봇 de7b)
- 경로 01 (09:49) 도착 4.2 cm, 경로 03 (10:31) 도착 5.0 cm — c2.27u~v 계열
- D2 출차 → 좌하단 코너 2차선 → 왼쪽 도로 (11:43) 도착 6.5 cm — c2.27z6
- D2 출차 → 좌하단 → 좌상단 코너 → 위쪽 도로 2차선 (11:49) 도착 4.2 cm — c2.27z7
- D1, D3, D4 출차: 코드상 경로 생성은 되지만 실주행 미확인 (D3/D4 는 반경 12 cm 곡선)

## 주요 변경 (c2.27u → z7)
- z2/z3: 주차 칸에서 제자리 회전 없이 두 곡선으로 출차, 출차 경로 추종 버그 수정
- z4/z7: 좌하단 코너와 왼쪽 도로 2차선에서 차선 구분 점선을 왼쪽 9.75 cm 에 유지
- z5: c2.27x blind 스위치 이름 충돌 수정 (AMODE_G3_BLINDPATH)
- z6: 카메라 차선이 없을 때 정지하지 않음 (기억 경로 → 흰 점선 → 조향 유지 전진)
- y: LiDAR 장애물 정지 해제 (pinky_guard stop_m:=0.0)
- 유지: arm 해제, 통신 끊김, 센서 끊김, 오도메트리 확인 정지

## 실행 (PC 아래 2)
    AMODE_G3_SIGNAL=0 bash <이 폴더>/run_drive_udp.sh
위 3 은 이 폴더의 connect_pinky.sh <로봇 IP> 로 가드 실행.
의존: ~/fms_repo_1/.../basic_drive, ~/amode_pc/turns_patch, ~/amode_pc/pc_env.sh,
~/calib/pinky_de7b.yaml, Docker 이미지 amode-lane-v4:jazzy-cpu.

## relocalize 힌트 (run_relocalize_hint.sh)
| 시작 | 힌트 |
|---|---|
| 경로 01/03 시작 | --yaw-hint -110 --xy-hint 2.33 0.46 |
| 경로 02 시작 | --yaw-hint -19 |
| D1 | --yaw-hint 164 --xy-hint 1.91 0.55 |
| D2 | --yaw-hint -16 --xy-hint 1.53 0.66 |
| D3 | --yaw-hint 164 --xy-hint 1.96 0.73 |
| D4 | --yaw-hint -16 --xy-hint 1.58 0.84 |
