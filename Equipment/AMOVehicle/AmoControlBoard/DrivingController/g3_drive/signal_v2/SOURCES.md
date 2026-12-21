# V2 신호등 인식 출처

[팀 Pinky Pro 코드](https://github.com/sesac-robotics/fms_repo_1/tree/feature/pinky-pro-autodrive/Equipment/AMOVehicle/AmoControlBoard/DrivingController/pinky_pro)에서 가져왔다.

- inference.py는 원본이다. Git blob 8a40f60511220e71584d562c6146ab5b100a9c10
- fixture.py는 pc_perception.py의 Fixture, 색상 및 영역 검증 함수와 settings.py의 해상도, 400ms 유효 시간을 기반으로 한다. 원본 Git blob 43a96f176914fd0b9734ad8f6b0decb418c419e1
- 북쪽 좌회전(x_n_e) 정지선에서만 검출 박스의 오른쪽 끝이 6~20px 늘어난 경우를 재검사한다. 정지 확인은 400ms 뒤 만료된다. 최근 3초 안에 신뢰도 0.70 이상이고 두 판정이 일치한 원본 박스 3개의 오른쪽 끝 중앙값을 쓴다. 현재 신뢰도도 0.70 이상이고 두 판정이 모두 황색일 때만 같은 프레임에서 V2와 색상을 다시 검사한다. 보정 후 녹색은 실제 녹색 픽셀을 요구한다. raw_box는 원본 검출 영역, box는 최종 판정 영역, raw_reason은 보정 시의 원래 판정이다.
- policy.py에서 녹색 3프레임 규칙을 적용했다. 원본 직선 코스의 두 번째 정지선 종료 정책과 별도 모터 제어기는 사용하지 않는다.
- 북쪽 좌우회전 및 동서 양방향 직진은 해당 신호등의 녹색이 3회 연속 확인돼야 진입을 허용한다. 세 관측이 모두 최근 400ms 안에 있어야 한다. 소등, 미검출, 색상 불일치, 오래된 결과, 적색, 황색에서는 정지선에서 대기한다.
- [신호등 검출 가중치](https://github.com/sesac-robotics/fms_repo_1/releases/tag/pinky-ai-interface-udp-v1.0.0)는 팀 setup-models.sh의 SHA-256 값과 대조했다. signal_thresholds.json은 팀 experiments/ai_interface/udp/models에서 가져왔다. 신호등의 물리적 색 배치는 원본 inference.py와 같이 왼쪽 빨강, 중앙 노랑, 오른쪽 초록이다.
- 이 PC에서는 기존 ~/Documents/yolo11 환경을 우선한다. requirements.txt는 원본 브랜치 권장 버전이다.
