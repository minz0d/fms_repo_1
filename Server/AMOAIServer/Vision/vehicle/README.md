# Vision 3 · 앞차와 후미등, 앞범퍼 기준 거리

640×480 JPEG를 받아 Pinky 차체를 찾고, 카메라 전방에 있는 후보에서 목표 차량을 고른다. 그 차량 박스에 속하는 후미등만 판정한다. 두 ONNX 세션은 서비스 시작 때 팀 설정의 SHA-256과 대조해서 한 번 로드한다. 시간에 따른 후미등 판정과 차체 추적은 송신 Pinky ID별로 관리한다.

| 파일 | 역할 |
| --- | --- |
| models/pinky_vehicle.onnx | 팀에서 전달한 pinky_driving_team.zip의 단일 차체 검출 모델 |
| models/pinky_light.onnx | 후미등 빨강·소등·좌측 노랑·우측 노랑 검출 모델 |
| upstream/config.json | 모델 해시와 후보 선택 설정. ZIP의 team_vehicle_intention_config.json과 값이 같음 |
| upstream/pipeline.py | 차체 검출, 전방 후보 선택, 후미등 연결 및 판정. [팀 코드](https://github.com/sesac-robotics/fms_repo_1/blob/ebb4c990c789ab2695c62cc625ed1571a06ba46b/Service/AMOAIServer/Vision/vehicle_intention/pipeline.py) |
| ranging/project.py, ranging/bbox_ground_range.py | ZIP에 포함된 지면 투영과 거리 계산 함수 |
| ranging/assets/ground_projection_checkerboard.json | 팀에서 보정한 640×480 카메라의 내부 파라미터와 장착 자세 |
| server.py | 동일 프레임의 앞차·후미등·거리를 묶어 AI Interface의 HTTP 요청에 응답 |

## 주행 노트북에서 읽는 필드

전체 결과 수신 경로는 `POST /vision/results`이고 차체·후미등·거리 정보는 최상위 `vehicle`에 있다.

| 필드 | 의미 |
| --- | --- |
| status, detections, bbox_xyxy | detected는 전방 대상 선택 성공. no_target이면 주변 차체가 검출됐어도 선택된 앞차가 없을 수 있음. 좌표는 원본 픽셀 |
| taillight_state, taillight_valid | 현재 관측값 RED, LEFT_YELLOW, RIGHT_YELLOW, OFF, UNKNOWN. 유효한 판정은 taillight_valid가 true인 경우 |
| range_status, front_bumper_gap_cm | estimated이면 관측 차량 앞범퍼 기준 전방 간격(cm). distance_m은 같은 값의 미터 표현 |
| calibration_id | 적용한 보정 프로필. 기본값 checkerboard_20261211_axle |

검출 박스 하단 중앙을 바닥에 투영하고, 차축 기준 전방 좌표에서 앞범퍼 오프셋 6cm를 뺀다. 차량 미선택(no_target), 해상도 불일치(resolution_mismatch), 화면 가장자리에서 잘린 박스 또는 유효한 지면 교점 없음(invalid_projection)이면 거리는 null이다. 실차 거리 오차는 카메라 장착 자세와 후면 박스 하단이 실제 범퍼 위치에 얼마나 가까운지에 따라 달라진다. 송신 차량마다 장착과 180도 영상 방향을 보정 조건과 대조해야 한다.

## 검증 자료

팀 [원본 시험 JPEG](https://github.com/sesac-robotics/fms_repo_1/tree/4da1a4b49b82a9b8e3010354f42fa5ff998d08f9/experiments/pinky_light_project/dataset/images/test) 48장을 파일명 순으로 한 장씩 UDP 송신하고, 빈 화면 1장을 추가했다. 동일 노트북에서 실제 Compose와 drive_receiver.py를 실행하고 프레임마다 HTTP 204 이후 수신기 출력과 본문을 대조했다. 주행 제어 명령은 전송하지 않았다. 기록은 [입력 파일명과 수신 JSON](../../../../experiments/ai_interface/udp/verification/vision3-http.jsonl)에 있다.
