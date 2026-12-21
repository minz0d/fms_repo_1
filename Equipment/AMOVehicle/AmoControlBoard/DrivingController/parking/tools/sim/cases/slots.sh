# tools/sim/cases/slots.sh - 칸 3 개 배치별 빈 칸 주차 22 회
# run_cases.sh 가 source 함 (rtf, viewer 는 run_cases 가 붙임). CASES 한 줄 = "이름  launch 인자들" (COMMON 뒤에 붙음)
# 칸 3 개 (A 앞, B 가운데, C 뒤) 의 채워진 칸 배치마다 빈 칸에 전진 / 후진 진입 (실물 지연 켬)
#   이름 = <채워진 칸>_<주차할 칸>_<f 전진 / r 후진>. parked = 세워 둘 핑키 (0 A, 1 B, 2 C), pick = n 번째 빈 칸,
#   slot_x = 평가용 정답 칸 중심 (A 0.370, B 0.600, C 0.830)
#   start_x -0.235 = 로봇 중심이 첫 구분선 (x 0.255) 에서 490 mm 뒤 (첫 칸이 카메라 시야에 들어온 채로 접근.
#     x 0 에서 출발하면 차선 쪽 선이 x 0.310 부터만 보여 칸 A 가 후보에서 빠짐, 12-04 확인)
# 실행: bash tools/sim/run_cases.sh slots (22 회, 2 배속 약 40 분), bash tools/sim/run_cases.sh slots BC_A_f none_C_r
REPEAT_DEFAULT=1
COMMON="scene:=scene_line_parallel_230_dark_w10_slots.yaml slot_length:=0.230 style:=multi keep_lines:=true
        lidar_model:=real_c1 tol_x:=0.005 line_margin:=0.006 search:=true eval:=true
        drive_model:=real_pinky1 max_dist:=0.9 start_x:=-0.235"
CASES=("BC_A_f    parked:=1,2  pick:=1 slot_x:=0.370 entry_gear:=1"
       "BC_A_r    parked:=1,2  pick:=1 slot_x:=0.370 entry_gear:=-1"
       "AB_C_f    parked:=0,1  pick:=1 slot_x:=0.830 entry_gear:=1"
       "AB_C_r    parked:=0,1  pick:=1 slot_x:=0.830 entry_gear:=-1"
       "A_B_f     parked:=0    pick:=1 slot_x:=0.600 entry_gear:=1"
       "A_B_r     parked:=0    pick:=1 slot_x:=0.600 entry_gear:=-1"
       "A_C_f     parked:=0    pick:=2 slot_x:=0.830 entry_gear:=1"
       "A_C_r     parked:=0    pick:=2 slot_x:=0.830 entry_gear:=-1"
       "B_A_f     parked:=1    pick:=1 slot_x:=0.370 entry_gear:=1"
       "B_A_r     parked:=1    pick:=1 slot_x:=0.370 entry_gear:=-1"
       "B_C_f     parked:=1    pick:=2 slot_x:=0.830 entry_gear:=1"
       "B_C_r     parked:=1    pick:=2 slot_x:=0.830 entry_gear:=-1"
       "C_A_f     parked:=2    pick:=1 slot_x:=0.370 entry_gear:=1"
       "C_A_r     parked:=2    pick:=1 slot_x:=0.370 entry_gear:=-1"
       "C_B_f     parked:=2    pick:=2 slot_x:=0.600 entry_gear:=1"
       "C_B_r     parked:=2    pick:=2 slot_x:=0.600 entry_gear:=-1"
       "none_A_f  parked:=none pick:=1 slot_x:=0.370 entry_gear:=1"
       "none_A_r  parked:=none pick:=1 slot_x:=0.370 entry_gear:=-1"
       "none_B_f  parked:=none pick:=2 slot_x:=0.600 entry_gear:=1"
       "none_B_r  parked:=none pick:=2 slot_x:=0.600 entry_gear:=-1"
       "none_C_f  parked:=none pick:=3 slot_x:=0.830 entry_gear:=1"
       "none_C_r  parked:=none pick:=3 slot_x:=0.830 entry_gear:=-1")
