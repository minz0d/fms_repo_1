# tools/sim/cases/lot_perp.sh - 주차장 v28 직각 주차 3a: 정답 칸 (지도) 에 전방 / 후방 주차 (탐색 없음)
# run_cases.sh 가 source 함 (rtf, viewer 는 run_cases 가 붙임). CASES 한 줄 = "이름  launch 인자들" (COMMON 뒤에 붙음)
#   이름 = <칸>_<f 전방 / r 후방>. 칸 = P·M·N 줄의 1 (왼쪽 옆 기둥), 3 (양옆 핑키), 7 (오른쪽 옆 기둥)
#   (그림 board/lot_v28_tests/lot_v28_perp_3a_test_slots_2026-12-10.png). parked = 나머지 직각 칸 모두 (장면 번호
#   3~9 P1~P7, 10~16 M1~M7, 17~23 N1~N7). 출발 = 그 줄 차로에서 칸과 나란한 자리 (lot_perp.perp_start)
# 실행 조건은 lot_par 과 같음: 실물 라이다·주행 지연, 선 여유 6 mm. 카메라 끔 (탐색 없음)
# 회차 k = seed k: 출발을 x, y ±20 mm, 방향 ±3 deg 안에서 흔듦 (로봇은 모름)
# 실행: bash tools/sim/run_cases.sh lot_perp (9 칸 x 2 x 3 회 = 54 회, 2 배속 약 55 분 (추정))
#       REPEAT=1 bash tools/sim/run_cases.sh lot_perp P3_f N7_r  (빠른 확인)
REPEAT_DEFAULT=3
LAUNCH=lot_sim.launch.py
START_SRV=/lot_drive/start
END_PAT="EVAL (DONE|STOP|FAIL)|lot drive FAIL"
SEED=1
BAG_TOPICS="/lot_drive/debug /lot_drive/state /perp_park/state /perp_park/path
            /odom /ground_truth /cmd_vel /cmd_vel_cmd /scan /scan_real /tf /tf_static"
COMMON="lidar_model:=real_c1 drive_model:=real_pinky1 keep_lines:=true line_margin:=0.006
        jitter_xy:=0.02 jitter_deg:=3"
CASES=()
for s in P1:3 P3:5 P7:9 M1:10 M3:12 M7:16 N1:17 N3:19 N7:23; do  # 칸 이름:장면 번호
  name=${s%%:*}
  parked=$(seq 3 23 | grep -vx "${s##*:}" | paste -sd,)
  for t in front:f rear:r; do
    CASES+=("${name}_${t##*:}  row:=${name:0:1} slot:=$name park_type:=${t%%:*} parked:=$parked")
  done
done
