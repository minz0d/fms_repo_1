# G3 실측 지도와 도로 표시

[print_board.yaml](print_board.yaml)은 도면의 축척과 위치를 기록합니다. ROS 맵 서버는 [print_grid.png](print_grid.png)를 읽고, [print_markings.py](print_markings.py)는 [print_board.png](print_board.png)의 도색을 RViz에 표시합니다. 실측 점유 지도는 [slam_reference/map_clean.yaml](slam_reference/map_clean.yaml)과 같은 폴더의 PGM 파일을 한 쌍으로 사용합니다.

[show_lanes.sh](show_lanes.sh)의 기본 설정은 [print_board.rviz](print_board.rviz)입니다. 화면에서 실측 벽과 레이저 스캔이 겹치는지, 추정한 차체의 위치와 방향이 실제 출발점과 맞는지 확인합니다. 계획선은 `/amode/g3_path`, 위치 추정값은 `/amcl_pose`에서 읽습니다.

`final_lanes.*`는 이전 도면을 따로 열 때 사용합니다. 현재 도면과 원점과 회전각이 다릅니다.
