# tools/sim/cases/rowend.sh - 줄 끝 판정: 빈 칸이 없는 줄에서 탐색이 줄 끝 END 로 멈추는지 (max_dist 1.2 m 보다 먼저)
# run_cases.sh 가 source 함 (rtf, viewer 는 run_cases 가 붙임). CASES 한 줄 = "이름  launch 인자들" (COMMON 뒤에 붙음)
#   full = 세 칸 모두 핑키, none_pick4 = 빈 칸 3 개인데 4 번째 빈 칸을 찾음 (없음). 둘 다 "row end" 로 END 여야 함
#   slot_x = 평가기 정답 칸 (END 라 쓰이지 않음), 출발은 slots 와 같음 (첫 구분선 490 mm 뒤)
# 실행: bash tools/sim/run_cases.sh rowend (3 회, 2 배속 약 4 분), 끝나면 grep -h "row end\|max_dist" runs/rowend/*.log
REPEAT_DEFAULT=1
COMMON="scene:=scene_line_parallel_230_dark_w10_slots.yaml slot_length:=0.230 style:=multi keep_lines:=true
        lidar_model:=real_c1 tol_x:=0.005 line_margin:=0.006 search:=true eval:=true
        drive_model:=real_pinky1 max_dist:=1.2 start_x:=-0.235"
CASES=("full_f      parked:=0,1,2 pick:=1 slot_x:=0.600 entry_gear:=1"
       "full_r      parked:=0,1,2 pick:=1 slot_x:=0.600 entry_gear:=-1"
       "none_pick4  parked:=none  pick:=4 slot_x:=0.600 entry_gear:=1")
