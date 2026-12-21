# scene_sim.launch.py: 장면 YAML 로 핑키 MuJoCo 시뮬 실행

`src/pinky_wall_parking_sim/launch/scene_sim.launch.py` 의 실행 구성 설명 (코드 파일 200 줄 규칙 때문에 따로 둠).

```text
실행 구성:
  1. 장면 YAML (scene 인자, 기본 config/scene_parallel_two.yaml) -> SDF (~/.cache/pinky_wall_parking/scene_<이름>.world)
     세워 둔 핑키는 pinky_description URDF (pinky_mujoco 가 펼침) 의 visual / collision mesh 그대로
  2. pinky_mujoco launch_sim.launch.py (world = 위 SDF)
     physics_config: MuJoCo 설정 YAML. 비우면 포크 기본값, 이름만 주면 이 패키지 config/ 에서 찾음
     (실물 카메라 640x480, 화각 53.5° = mujoco_real_camera.yaml)
     start_x: 로봇 출발 x (m, 장면 좌표). 비우면 장면 YAML 의 start 그대로 (첫 칸까지 거리 바꿔 시험할 때)
     start_y: 로봇 출발 y (m, 장면 좌표). 비우면 장면 YAML 의 start 그대로 (칸 옆 거리 바꿔 시험할 때)
     parked: 세워 둘 핑키 고르기. 비우면 장면 그대로, none = 없음, "0,2" = 장면 parked 의 0 번과 2 번만
     start_yaw: 로봇 출발 방향 (deg, 장면 좌표, + = 왼쪽). 비우면 YAML 그대로 (차선과 나란하지 않게 출발)
     rtf: 배속 (시뮬 초 / 실제 초, 기본 1). 시뮬 시각·주기·지연은 그대로, PC 가 못 따라가면 낼 수 있는 만큼만 (로그에 표시)
  3. 세워 둔 핑키 정답 위치 static tf: world -> parked_<i> (평가용)
     parked_tf_node 하나가 모두 발행 (LOCALHOST 탐색은 한 PC 의 ROS 프로세스 32 개까지만 서로 찾음)
  4. lidar_model: ideal (기본, /scan 그대로) / real_c1 (scan_realism_node: /scan -> 실물 특성 -> /scan_real,
     값 = config/lidar_real_c1.yaml). 처리 노드는 scan:=/scan_real 로 remap
  5. drive_model: ideal (기본, 명령이 바로 반영) / real_pinky1 (drive_lag_node: /cmd_vel_cmd -> 실물 반응 지연 -> /cmd_vel,
     값 = config/drive_real_pinky1.yaml). 주행 노드는 cmd_vel:=/cmd_vel_cmd 로 remap
```
