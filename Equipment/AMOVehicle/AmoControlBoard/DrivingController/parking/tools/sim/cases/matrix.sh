# tools/sim/cases/matrix.sh - 전진 / 후진 x 주행 지연 회귀 8 회
# run_cases.sh 가 source 함 (rtf, viewer 는 run_cases 가 붙임). CASES 한 줄 = "이름  launch 인자들" (COMMON 뒤에 붙음)
# 전진 / 후진 x 지연 없음 / 실물 지연 (real_pinky1), 각 2 회 = 회귀 8 회 (판 scene, 칸 B)
# 실행: bash tools/sim/run_cases.sh matrix (8 회, 2 배속 약 15 분), bash tools/sim/run_cases.sh matrix fwd_lag
REPEAT_DEFAULT=2
COMMON="scene:=scene_line_parallel_230_dark_board_w10.yaml slot_length:=0.230 style:=multi keep_lines:=true
        lidar_model:=real_c1 tol_x:=0.005 line_margin:=0.006 search:=true eval:=true"
CASES=("fwd_ideal  entry_gear:=1  drive_model:=ideal"
       "fwd_lag    entry_gear:=1  drive_model:=real_pinky1"
       "rev_ideal  entry_gear:=-1 drive_model:=ideal"
       "rev_lag    entry_gear:=-1 drive_model:=real_pinky1")
