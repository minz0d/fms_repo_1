# tools/sim/cases/start.sh - 출발 옆 위치·방향 15 회
# run_cases.sh 가 source 함 (rtf, viewer 는 run_cases 가 붙임). CASES 한 줄 = "이름  launch 인자들" (COMMON 뒤에 붙음)
# 출발 옆 위치 x 방향 15 회. 차선 쪽 선 y -0.140, A·C 에 핑키, B 에 전진 진입
#   이름 = y<선 중심에서 옆 거리 mm>_<m 오른쪽 / p 왼쪽 방향 deg>
# 실행: bash tools/sim/run_cases.sh start (15 회, 2 배속 약 30 분)
REPEAT_DEFAULT=1
COMMON="scene:=scene_line_parallel_230_dark_w10_slots.yaml slot_length:=0.230 style:=multi keep_lines:=true
        lidar_model:=real_c1 tol_x:=0.005 line_margin:=0.006 search:=true eval:=true
        drive_model:=real_pinky1 max_dist:=0.9 start_x:=-0.235"
CASES=("y070_m10  parked:=0,2 pick:=1 slot_x:=0.600 entry_gear:=1 start_y:=-0.070 start_yaw:=-10"
       "y070_p00  parked:=0,2 pick:=1 slot_x:=0.600 entry_gear:=1 start_y:=-0.070 start_yaw:=0"
       "y070_p10  parked:=0,2 pick:=1 slot_x:=0.600 entry_gear:=1 start_y:=-0.070 start_yaw:=10"
       "y090_m10  parked:=0,2 pick:=1 slot_x:=0.600 entry_gear:=1 start_y:=-0.050 start_yaw:=-10"
       "y090_p00  parked:=0,2 pick:=1 slot_x:=0.600 entry_gear:=1 start_y:=-0.050 start_yaw:=0"
       "y090_p10  parked:=0,2 pick:=1 slot_x:=0.600 entry_gear:=1 start_y:=-0.050 start_yaw:=10"
       "y110_m10  parked:=0,2 pick:=1 slot_x:=0.600 entry_gear:=1 start_y:=-0.030 start_yaw:=-10"
       "y110_p00  parked:=0,2 pick:=1 slot_x:=0.600 entry_gear:=1 start_y:=-0.030 start_yaw:=0"
       "y110_p10  parked:=0,2 pick:=1 slot_x:=0.600 entry_gear:=1 start_y:=-0.030 start_yaw:=10"
       "y140_m10  parked:=0,2 pick:=1 slot_x:=0.600 entry_gear:=1 start_y:=0.000 start_yaw:=-10"
       "y140_p00  parked:=0,2 pick:=1 slot_x:=0.600 entry_gear:=1 start_y:=0.000 start_yaw:=0"
       "y140_p10  parked:=0,2 pick:=1 slot_x:=0.600 entry_gear:=1 start_y:=0.000 start_yaw:=10"
       "y160_m10  parked:=0,2 pick:=1 slot_x:=0.600 entry_gear:=1 start_y:=0.020 start_yaw:=-10"
       "y160_p00  parked:=0,2 pick:=1 slot_x:=0.600 entry_gear:=1 start_y:=0.020 start_yaw:=0"
       "y160_p10  parked:=0,2 pick:=1 slot_x:=0.600 entry_gear:=1 start_y:=0.020 start_yaw:=10")
