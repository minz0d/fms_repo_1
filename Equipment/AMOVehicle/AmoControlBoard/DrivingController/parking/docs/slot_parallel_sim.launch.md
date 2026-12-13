# slot_parallel_sim.launch.py: 시뮬 라인 평행 칸 주차 실행

`src/pinky_wall_parking_maneuver/launch/slot_parallel_sim.launch.py` 의 인자·실행 설명 (코드 파일 200 줄 규칙 때문에 따로 둠).

```text
인자: scene (config 파일 이름), slot_length / slot_width (장면의 칸 길이·폭 m = 선 가운데 간격. 폭 기본 0.120 = 라인 장면 모두),
      style (multi / video), entry_gear (-1 후진 / +1 전진 진입), slot_x, slot_y,
      start_x (로봇 출발 x m, 장면 좌표, 비우면 0), start_y, start_yaw, keep_lines (true = 칸 선 넘지 않기),
      use_gpu, viewer, camera, physics_config, rtf (배속, 기본 1 = 실시간. 2 = 시뮬 2 배 빠르게, scene_sim 참고),
      lidar_model (ideal = /scan 그대로 / real_c1 = 실물 특성 /scan_real + 노드 laser yaw -2.2°, 근거리 보정),
      parked (세워 둘 핑키: 비우면 장면 그대로 / none / 장면 parked 의 번호 "0,2"),
      pick (0 = 가장 좋은 후보 / n = 진행 방향으로 n 번째 빈 칸), max_dist (탐색 거리 한도 m, 비우면 노드 기본),
      cruise_v (탐색 직진 속도 m/s, 비우면 노드 기본 0.03),
      drive_model (ideal = 명령이 바로 반영 / real_pinky1 = 실물 반응 지연, 노드 명령은 /cmd_vel_cmd 로 나감),
      tol_x (정렬 허용 길이 방향 m, 비우면 SlotParams 기본),
      eval (true = slot_parallel_eval: MuJoCo 정답 위치로 최종 자세·칸 선 침범·이웃 거리·odom 오차 요약),
      search (true = slot_search_node 로 칸 찾기, 시작은 /slot_search/start),
      line_margin (keep_lines 칸 선 여유 m, 비우면 SlotParams 기본 0),
      compressed (true = 영상을 JPEG 압축 영상 camera/image_raw/compressed 로 다시 발행 (image_transport republish,
        실물과 같은 토픽) 하고 탐색 노드가 그것을 받음, search 일 때만)
      size_free (true = 탐색 노드가 표준 칸 크기 없이 카메라로 잰 변 + 본 나눔 선 기억으로 칸 찾기, 기본 false),
      slot_yaw (평가 정답 칸의 진행 방향, 장면 좌표 deg, 비우면 0. 출발이 -x 쪽인 주차장 (lot_sim) 은 180)
      park_node (slot_parallel = 평행 주차 노드 / perp_park = 직각 주차 노드, 토픽·서비스 앞 이름도 같음),
      slot_kind (평가기 칸 종류: parallel / perp. perp 는 slot_yaw = 칸 입구 -> 안쪽, slot_length = 깊이,
      slot_width = 폭 (주차 노드에도 넘김), 침범 = 양옆 칸, 넘침 = 뒤 선, 끝 자세 = 목표와 차이),
      max_align (정렬 횟수 한도, 비우면 노드 기본 3. 직각 3a 는 lot_sim 이 1)
실행: ros2 launch pinky_wall_parking_maneuver slot_parallel_sim.launch.py entry_gear:=-1
      ros2 launch pinky_wall_parking_maneuver slot_parallel_sim.launch.py scene:=scene_line_parallel_230.yaml \
          slot_length:=0.230 style:=video
      ros2 launch pinky_wall_parking_maneuver slot_parallel_sim.launch.py scene:=scene_line_parallel_230.yaml \
          slot_length:=0.230 style:=video entry_gear:=1 start_y:=-0.040
      ros2 launch pinky_wall_parking_maneuver slot_parallel_sim.launch.py scene:=scene_line_parallel_230.yaml \
          slot_length:=0.230 style:=multi entry_gear:=1 keep_lines:=true
      ros2 launch pinky_wall_parking_maneuver slot_parallel_sim.launch.py scene:=scene_line_parallel_230.yaml \
          slot_length:=0.230 style:=multi entry_gear:=1 keep_lines:=true lidar_model:=real_c1
      ros2 service call /slot_parallel/start std_srvs/srv/Trigger
      ros2 launch pinky_wall_parking_maneuver slot_parallel_sim.launch.py scene:=scene_line_parallel_230.yaml \
          slot_length:=0.230 style:=multi entry_gear:=1 keep_lines:=true lidar_model:=real_c1 search:=true eval:=true
      ros2 service call /slot_search/start std_srvs/srv/Trigger
```
