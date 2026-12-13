# tools/sim/cases/lot_par.sh - 주차장 v28: 입구 출발 -> 평행 주차 차로 -> 칸 A·B·C 중 첫 빈 칸 주차 (1 단계)
# run_cases.sh 가 source 함 (rtf, viewer 는 run_cases 가 붙임). CASES 한 줄 = "이름  launch 인자들" (COMMON 뒤에 붙음)
#   이름 = <찬 칸>_<주차할 칸>_<f 전진 / r 후진 진입>. parked = 세워 둘 핑키 (v28 장면 번호 0 A, 1 B, 2 C),
#   pick 1 = 진행 방향 첫 빈 칸 (규칙 판단), slot = 평가 정답 칸 (지도 칸 이름). ABC_full = 다 참 -> U 턴·출구 EXITED 가 정답
# 실행 조건은 평행 칸 묶음 (slots.sh) 과 같음: 실물 라이다·주행 지연, 선 여유 6 mm, 정렬 5 mm
# 회차 k = seed k: 출발을 x, y ±20 mm, 방향 ±3 deg 안에서 흔듦 (손으로 놓는 오차 정도 (추정), 로봇은 모름)
# 녹화 (학습 데이터): 판단 기록·상태·자세·정답·스캔·주차 경로 (bag_video 경로선). 영상은 크기 때문에 뺌 (2 단계 칸 인식 학습 때 /camera/image_raw 추가)
# 실행: bash tools/sim/run_cases.sh lot_par (15 조건 x 3 회, 2 배속 약 2.5 시간 (추정))
#       REPEAT=1 bash tools/sim/run_cases.sh lot_par BC_A_f ABC_full  (빠른 확인)
REPEAT_DEFAULT=3
LAUNCH=lot_sim.launch.py
START_SRV=/lot_drive/start
END_PAT="EVAL (DONE|STOP|FAIL)|lot drive (EXITED|FAIL)"
SEED=1
BAG_TOPICS="/lot_drive/debug /lot_drive/state /slot_search/debug /slot_search/state /slot_parallel/state
            /slot_parallel/goal /slot_parallel/goal_size /slot_parallel/goal_occ /slot_parallel/path
            /odom /ground_truth /cmd_vel /cmd_vel_cmd /scan /scan_real /tf /tf_static"
COMMON="lidar_model:=real_c1 drive_model:=real_pinky1 keep_lines:=true line_margin:=0.006 tol_x:=0.005
        style:=multi jitter_xy:=0.02 jitter_deg:=3"
CASES=("BC_A_f    parked:=1,2   pick:=1 slot:=A entry_gear:=1"
       "BC_A_r    parked:=1,2   pick:=1 slot:=A entry_gear:=-1"
       "AC_B_f    parked:=0,2   pick:=1 slot:=B entry_gear:=1"
       "AC_B_r    parked:=0,2   pick:=1 slot:=B entry_gear:=-1"
       "AB_C_f    parked:=0,1   pick:=1 slot:=C entry_gear:=1"
       "AB_C_r    parked:=0,1   pick:=1 slot:=C entry_gear:=-1"
       "A_B_f     parked:=0     pick:=1 slot:=B entry_gear:=1"
       "A_B_r     parked:=0     pick:=1 slot:=B entry_gear:=-1"
       "B_A_f     parked:=1     pick:=1 slot:=A entry_gear:=1"
       "B_A_r     parked:=1     pick:=1 slot:=A entry_gear:=-1"
       "C_A_f     parked:=2     pick:=1 slot:=A entry_gear:=1"
       "C_A_r     parked:=2     pick:=1 slot:=A entry_gear:=-1"
       "none_A_f  parked:=none  pick:=1 slot:=A entry_gear:=1"
       "none_A_r  parked:=none  pick:=1 slot:=A entry_gear:=-1"
       "ABC_full  parked:=0,1,2 pick:=1 slot:=A entry_gear:=1")
