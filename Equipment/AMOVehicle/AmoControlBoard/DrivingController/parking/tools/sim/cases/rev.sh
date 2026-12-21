# tools/sim/cases/rev.sh - 후진 진입 출발 위치 4 조건
# run_cases.sh 가 source 함 (rtf, viewer 는 run_cases 가 붙임). CASES 한 줄 = "이름  launch 인자들" (COMMON 뒤에 붙음)
# 후진 진입 4 조건: 정답 칸 B (판 scene, 이웃 핑키 A·C), 출발 옆 위치 선 중심에서 140 / 79 mm, 지연 없음 / 실물 지연
# 실행: bash tools/sim/run_cases.sh rev (4 회, 2 배속 약 8 분)
REPEAT_DEFAULT=1
COMMON="scene:=scene_line_parallel_230_dark_board_w10.yaml slot_length:=0.230 style:=multi keep_lines:=true
        lidar_model:=real_c1 tol_x:=0.005 line_margin:=0.006 search:=true eval:=true"
CASES=("rev_ideal_y140  entry_gear:=-1 drive_model:=ideal"
       "rev_ideal_y079  entry_gear:=-1 drive_model:=ideal start_y:=-0.061"
       "rev_lag_y140    entry_gear:=-1 drive_model:=real_pinky1"
       "rev_lag_y079    entry_gear:=-1 drive_model:=real_pinky1 start_y:=-0.061")
